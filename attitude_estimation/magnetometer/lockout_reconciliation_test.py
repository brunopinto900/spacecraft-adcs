"""
Reconciles the two different lockout numbers quoted in the report:
  - magnetometer_mtb_contamination_test.py (MTB pulse, mismatched sigma0):
    175/2081 (Euclidean), 272/2081 (Mahalanobis) "false rejections outside
    the pulse" -- a count over the "quiet" window, which EXCLUDES both the
    pulse and the first 0.1*period (~110 steps) of warm-up.
  - init_lockout_test.py (no MTB pulse, same mismatched sigma0): 284
    (Euclidean), 381 (Mahalanobis) steps -- the length of the SINGLE
    contiguous rejection streak starting at t=0, with NO warm-up exclusion.

Both describe the same underlying lockout episode (it starts at t=0 and
is a single contiguous streak in both cases), measured over different
windows. This script runs ONE simulation (same seed=0, same sigma0=0.5deg
mismatch, same MTB disturbance as the main case study) and reports the
episode length under BOTH conventions side by side, to confirm they
reconcile exactly rather than just approximately.

Writes results/lockout_reconciliation.csv and .png.
"""
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import csv

from mekf_vs_ekf import MEKF, A_of_q, quat_mul, delta_q, error_vector, transition, skew
from config import mu, r_LEO
from magnetometer_model import dipole_moment_inertial, magnetic_field_inertial

HERE = os.path.dirname(os.path.abspath(__file__))
RESULTS = os.path.join(os.path.dirname(HERE), "results")

DEG = np.pi / 180.0
SEED = 0
TRUE_ERR_DEG = 10.0
SIGMA0_MISMATCHED_DEG = 0.5
MAHA_THRESHOLD_DF3 = 14.1563
PULSE_START_FRAC = 0.6
PULSE_DURATION = 30.0
DELTA_B = 2500.0

i_r0 = np.array([0.0, 1.0, 0.0])
k = np.array([0.3, 0.0, 0.95]); k = k / np.linalg.norm(k)
theta_dot = np.sqrt(mu / r_LEO**3)
period = 2 * np.pi / theta_dot
m_N = dipole_moment_inertial()
PULSE_START = PULSE_START_FRAC * period

def field_vector(t):
    theta = theta_dot * t
    i_r = i_r0 * np.cos(theta) + np.cross(k, i_r0) * np.sin(theta)
    return magnetic_field_inertial(r_LEO * i_r, m_N)

def mtb_disturbance(t, with_pulse):
    if with_pulse and PULSE_START <= t < PULSE_START + PULSE_DURATION:
        return DELTA_B * np.array([1.0, 1.0, 1.0]) / np.sqrt(3)
    return np.zeros(3)

sigma_g = 1e-3
sigma_mag = 0.5 * DEG
err_axis = np.array([1.0, 1.0, 1.0]) / np.sqrt(3)
dt = 5.0
n_steps = int(2 * period / dt)


def run(gate, with_pulse):
    q_true = np.array([0.0, 0.0, 0.0, 1.0])
    q_hat0 = quat_mul(delta_q(err_axis * TRUE_ERR_DEG * DEG), q_true)
    mekf = MEKF(q_hat0.copy(), sigma0=SIGMA0_MISMATCHED_DEG * DEG)
    rng = np.random.default_rng(SEED)

    t_hist = np.zeros(n_steps + 1)
    rejected = np.zeros(n_steps + 1, dtype=bool)

    for step in range(1, n_steps + 1):
        t = step * dt
        t_hist[step] = t
        q_true = transition(np.zeros(3), dt) @ q_true
        q_true /= np.linalg.norm(q_true)
        w_gyro = rng.normal(0.0, sigma_g / np.sqrt(dt), 3)
        mekf.predict(w=w_gyro, dt=dt, sigma_g=sigma_g)

        B_N = field_vector(t)
        v_N = B_N / np.linalg.norm(B_N)
        B_true_body = A_of_q(q_true) @ B_N
        B_contam = B_true_body + mtb_disturbance(t, with_pulse)
        v_true_dir = B_true_body / np.linalg.norm(B_true_body)
        v_contam_dir = B_contam / np.linalg.norm(B_contam)
        noise = rng.normal(0.0, sigma_mag, 3)
        v_meas = v_contam_dir + np.cross(noise, v_contam_dir)
        v_meas /= np.linalg.norm(v_meas)

        v_pred = A_of_q(mekf.q) @ v_N
        innov = v_meas - v_pred
        H = skew(v_pred)
        S = H @ mekf.P @ H.T + sigma_mag**2 * np.eye(3)

        if gate == "euclidean":
            stat, thresh = np.linalg.norm(innov), 3 * np.sqrt(np.trace(S))
        else:
            stat, thresh = innov @ np.linalg.inv(S) @ innov, MAHA_THRESHOLD_DF3

        rej = stat > thresh
        if not rej:
            mekf.correct(v_meas, v_N, sigma_mag)
        rejected[step] = rej

    return t_hist, rejected


rows = []
print("=== Reconciliation: one seed (%d), one config (sigma0=%.1f deg mismatched vs true %.0f deg) ===" %
      (SEED, SIGMA0_MISMATCHED_DEG, TRUE_ERR_DEG))
for gate in ["euclidean", "mahalanobis"]:
    for with_pulse, label in [(False, "no MTB pulse (init_lockout_test.py config)"),
                               (True, "with MTB pulse (magnetometer_mtb_contamination_test.py config)")]:
        t_hist, rejected = run(gate, with_pulse)

        # convention 1: contiguous streak from t=0 (init_lockout_test.py)
        episode_len = 0
        for v in rejected[1:]:
            if v:
                episode_len += 1
            else:
                break

        # convention 2: "quiet window" count (MTB test) -- excludes the pulse
        # window and the first 0.1*period warm-up
        pulse_idx = (t_hist >= PULSE_START) & (t_hist < PULSE_START + PULSE_DURATION) if with_pulse else np.zeros_like(t_hist, dtype=bool)
        quiet_idx = (~pulse_idx) & (t_hist > 0.1 * period)
        n_false_quiet = int(np.sum(rejected & quiet_idx))
        n_quiet_total = int(np.sum(quiet_idx))
        warmup_cutoff_step = int(np.ceil(0.1 * period / dt))

        print("  %-12s | %-55s | episode_len(from t=0)=%3d | quiet-window false=%d/%d | warmup_cutoff=%d steps" %
              (gate, label, episode_len, n_false_quiet, n_quiet_total, warmup_cutoff_step))
        rows.append(dict(gate=gate, with_pulse=with_pulse, episode_len=episode_len,
                          quiet_false=n_false_quiet, quiet_total=n_quiet_total,
                          warmup_cutoff_steps=warmup_cutoff_step,
                          predicted_quiet_false=max(0, episode_len - warmup_cutoff_step)))

print("\nReconciliation check: quiet-window false count should equal episode_len minus the")
print("warm-up steps that the episode overlaps with (since the episode starts at t=0):")
for r in rows:
    print("  %-12s pulse=%-5s: episode_len=%3d - warmup=%3d = %3d  (actual quiet false = %3d)  %s" %
          (r["gate"], r["with_pulse"], r["episode_len"], r["warmup_cutoff_steps"],
           r["predicted_quiet_false"], r["quiet_false"],
           "MATCH" if r["predicted_quiet_false"] == r["quiet_false"] else "MISMATCH"))

os.makedirs(RESULTS, exist_ok=True)
with open(os.path.join(RESULTS, "lockout_reconciliation.csv"), "w", newline="") as f:
    writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
    writer.writeheader()
    writer.writerows(rows)

fig, ax = plt.subplots(figsize=(7, 4.5))
labels = ["Euclid\n(no pulse)", "Euclid\n(w/ pulse)", "Maha\n(no pulse)", "Maha\n(w/ pulse)"]
episode = [r["episode_len"] for r in rows]
quiet = [r["quiet_false"] for r in rows]
x = np.arange(4)
ax.bar(x - 0.2, episode, width=0.4, label="Episode length from t=0\n(init_lockout_test.py)", color="#4C72B0")
ax.bar(x + 0.2, quiet, width=0.4, label="Quiet-window false count\n(mtb_contamination_test.py)", color="#DD8452")
ax.set_xticks(x); ax.set_xticklabels(labels)
ax.set_ylabel("Steps")
ax.set_title("Same lockout episode, two different reporting windows\n(seed=%d, sigma0=%.1f deg vs true %.0f deg)" %
              (SEED, SIGMA0_MISMATCHED_DEG, TRUE_ERR_DEG))
ax.legend(fontsize=8)
fig.tight_layout()
fig.savefig(os.path.join(RESULTS, "lockout_reconciliation.png"), dpi=130)
print("\nWrote results/lockout_reconciliation.csv and .png")
