"""
Part 2, item C: ROC at matched false-alarm rates -- the real Mahalanobis vs.
Euclidean comparison. Builds an empirical ROC curve for each gate statistic
(Euclidean |innov|, Mahalanobis 3x3 d^2) by:
  1. Pooling a large "quiet" (no-pulse) sample of each statistic (reusing the
     same 50-seed, matched-sigma0 simulation as empirical_vs_nominal_far_test.py)
     to define the false-alarm rate (FAR) at any candidate threshold.
  2. For each pulse magnitude in {0.5,1,2,3,5,10,20} x sigma, injecting a
     fixed-direction 6-step contamination pulse at a pulse-magnitude-specific
     but fixed set of (pseudo-random, seeded) start times across 50 seeds, and
     pooling the per-step statistic DURING the pulse as the "detection" sample.
  3. Sweeping thresholds drawn from the quiet pool's own empirical quantiles,
     to get (FAR, detection probability) pairs -- the empirical ROC.
  4. Reporting detection probability at FAR = 1e-4, 1e-3, 1e-2 (log-interpolated).

Writes results/roc_matched_far.csv (one row per gate x magnitude x FAR target)
and results/roc_curves.png.
"""
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import csv
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from mekf_vs_ekf import MEKF, A_of_q, quat_mul, delta_q, transition, skew
from config import mu, r_LEO
from magnetometer_model import dipole_moment_inertial, magnetic_field_inertial

HERE = os.path.dirname(os.path.abspath(__file__))
RESULTS = os.path.join(os.path.dirname(HERE), "results")

DEG = np.pi / 180.0
N_SEEDS = 50
TRUE_ERR_DEG = 10.0
SIGMA0_DEG = 10.0
PULSE_LEN_STEPS = 6
MAGNITUDES = [0.5, 1, 2, 3, 5, 10, 20]
FAR_TARGETS = [1e-4, 1e-3, 1e-2]

i_r0 = np.array([0.0, 1.0, 0.0])
k = np.array([0.3, 0.0, 0.95]); k = k / np.linalg.norm(k)
theta_dot = np.sqrt(mu / r_LEO**3)
period = 2 * np.pi / theta_dot
m_N = dipole_moment_inertial()

def field_vector(t):
    theta = theta_dot * t
    i_r = i_r0 * np.cos(theta) + np.cross(k, i_r0) * np.sin(theta)
    return magnetic_field_inertial(r_LEO * i_r, m_N)

sigma_g = 1e-3
sigma_mag = 0.5 * DEG
err_axis = np.array([1.0, 1.0, 1.0]) / np.sqrt(3)
dt = 5.0
n_steps = int(2 * period / dt)
warmup_steps = int(np.ceil(0.1 * period / dt))
pulse_dir = np.array([1.0, 1.0, 1.0]) / np.sqrt(3)  # body-frame, same convention as the MTB test


def run(seed, pulse_magnitude_sigma=0.0, pulse_start_step=None):
    """pulse_magnitude_sigma: contamination angle injected as a fixed rotation
    of the measured direction, in units of sigma_mag (0 = clean/quiet run)."""
    q_true = np.array([0.0, 0.0, 0.0, 1.0])
    q_hat0 = quat_mul(delta_q(err_axis * TRUE_ERR_DEG * DEG), q_true)
    mekf = MEKF(q_hat0.copy(), sigma0=SIGMA0_DEG * DEG)
    rng = np.random.default_rng(seed)

    euclid, d3 = [], []
    pulse_angle = pulse_magnitude_sigma * sigma_mag  # contamination size, radians

    for step in range(1, n_steps + 1):
        t = step * dt
        q_true = transition(np.zeros(3), dt) @ q_true
        q_true /= np.linalg.norm(q_true)
        w_gyro = rng.normal(0.0, sigma_g / np.sqrt(dt), 3)
        mekf.predict(w=w_gyro, dt=dt, sigma_g=sigma_g)

        B_N = field_vector(t)
        v_N = B_N / np.linalg.norm(B_N)
        B_true_body = A_of_q(q_true) @ B_N
        v_true_dir = B_true_body / np.linalg.norm(B_true_body)

        in_pulse = (pulse_start_step is not None and
                    pulse_start_step <= step < pulse_start_step + PULSE_LEN_STEPS)
        if in_pulse and pulse_angle > 0:
            # fixed-direction contamination: rotate the true direction toward
            # pulse_dir by pulse_angle (a tangential perturbation of known size)
            tangential = pulse_dir - np.dot(pulse_dir, v_true_dir) * v_true_dir
            if np.linalg.norm(tangential) > 1e-9:
                tangential /= np.linalg.norm(tangential)
            v_contam_dir = v_true_dir + pulse_angle * tangential
            v_contam_dir /= np.linalg.norm(v_contam_dir)
        else:
            v_contam_dir = v_true_dir

        noise = rng.normal(0.0, sigma_mag, 3)
        v_meas = v_contam_dir + np.cross(noise, v_contam_dir)
        v_meas /= np.linalg.norm(v_meas)

        v_pred = A_of_q(mekf.q) @ v_N
        innov = v_meas - v_pred
        H = skew(v_pred)
        S = H @ mekf.P @ H.T + sigma_mag**2 * np.eye(3)

        euclid.append(np.linalg.norm(innov))
        d3.append(innov @ np.linalg.inv(S) @ innov)

        mekf.correct(v_meas, v_N, sigma_mag)

    euclid = np.array(euclid); d3 = np.array(d3)
    if pulse_start_step is not None:
        pulse_idx = slice(pulse_start_step - 1, pulse_start_step - 1 + PULSE_LEN_STEPS)
        return euclid[pulse_idx], d3[pulse_idx]
    return euclid[warmup_steps:], d3[warmup_steps:]


print("Building quiet pool (50 seeds, no pulse)...")
quiet_euclid, quiet_d3 = [], []
for seed in range(N_SEEDS):
    e, d = run(seed, pulse_magnitude_sigma=0.0, pulse_start_step=None)
    quiet_euclid.append(e); quiet_d3.append(d)
quiet_euclid = np.concatenate(quiet_euclid)
quiet_d3 = np.concatenate(quiet_d3)
print("  quiet pool size:", len(quiet_euclid))

rng_times = np.random.default_rng(12345)
pulse_start_range = (warmup_steps + 10, n_steps - PULSE_LEN_STEPS - 10)

results_rows = []
roc_data = {}  # (gate, magnitude) -> (far_array, detect_array)

for mag in MAGNITUDES:
    pulse_euclid, pulse_d3 = [], []
    for seed in range(N_SEEDS):
        pulse_start = int(rng_times.integers(*pulse_start_range))
        e, d = run(seed, pulse_magnitude_sigma=mag, pulse_start_step=pulse_start)
        pulse_euclid.append(e); pulse_d3.append(d)
    pulse_euclid = np.concatenate(pulse_euclid)
    pulse_d3 = np.concatenate(pulse_d3)

    for gate_name, quiet_sample, pulse_sample in [
        ("euclidean", quiet_euclid, pulse_euclid),
        ("mahalanobis", quiet_d3, pulse_d3),
    ]:
        # thresholds from quiet sample's own quantiles (dense near the tail)
        quantiles = 1 - np.geomspace(1e-5, 0.5, 400)
        thresholds = np.quantile(quiet_sample, quantiles)
        far = np.array([np.mean(quiet_sample > th) for th in thresholds])
        detect = np.array([np.mean(pulse_sample > th) for th in thresholds])
        order = np.argsort(far)
        far_sorted, detect_sorted = far[order], detect[order]
        roc_data[(gate_name, mag)] = (far_sorted, detect_sorted)

        for far_target in FAR_TARGETS:
            # interpolate detection probability at this FAR (log-FAR interpolation)
            valid = far_sorted > 0
            if valid.sum() < 2:
                det_at_target = np.nan
            else:
                det_at_target = np.interp(np.log10(far_target),
                                           np.log10(far_sorted[valid]),
                                           detect_sorted[valid])
            results_rows.append(dict(gate=gate_name, magnitude_sigma=mag,
                                      far_target=far_target, detection_prob=det_at_target,
                                      n_pulse_samples=len(pulse_sample)))

print("\n=== Detection probability at matched false-alarm rates ===")
print("%-12s %8s %10s %10s %10s" % ("gate", "mag(sigma)", "FAR=1e-4", "FAR=1e-3", "FAR=1e-2"))
for gate_name in ["euclidean", "mahalanobis"]:
    for mag in MAGNITUDES:
        vals = [r["detection_prob"] for r in results_rows
                if r["gate"] == gate_name and r["magnitude_sigma"] == mag]
        print("%-12s %8.1f %10.4f %10.4f %10.4f" % (gate_name, mag, vals[0], vals[1], vals[2]))

os.makedirs(RESULTS, exist_ok=True)
with open(os.path.join(RESULTS, "roc_matched_far.csv"), "w", newline="") as f:
    writer = csv.DictWriter(f, fieldnames=list(results_rows[0].keys()))
    writer.writeheader()
    writer.writerows(results_rows)
print("\nWrote results/roc_matched_far.csv")

fig, axes = plt.subplots(2, 4, figsize=(18, 8), sharex=True, sharey=True)
for ax, mag in zip(axes.flat, MAGNITUDES):
    for gate_name, color in [("euclidean", "#55A868"), ("mahalanobis", "#C44E52")]:
        far_sorted, detect_sorted = roc_data[(gate_name, mag)]
        ax.plot(far_sorted, detect_sorted, color=color, label=gate_name)
    ax.set_xscale("log")
    ax.set_xlim(1e-5, 1)
    ax.set_ylim(0, 1.02)
    ax.set_title("magnitude = %.1f sigma" % mag)
    ax.grid(True, alpha=0.3)
axes.flat[0].legend(fontsize=8)
axes.flat[-1].axis("off")
for ax in axes[1]:
    ax.set_xlabel("False-alarm rate")
for ax in axes[:, 0]:
    ax.set_ylabel("Detection probability")
fig.suptitle("ROC: Euclidean vs. Mahalanobis, by contamination magnitude (N=%d seeds/magnitude)" % N_SEEDS)
fig.tight_layout()
fig.savefig(os.path.join(RESULTS, "roc_curves.png"), dpi=120)
print("Wrote results/roc_curves.png")
