"""
Part 2, item A: open-loop innovation log. A single clean magnetometer filter,
no gate, correction always applied (matched sigma0=10deg, true 10deg initial
error, same convention as the rest of this session's lockout work). Logs,
per step: the innovation (y - v_hat_pred), S (3x3), the 3x3 Mahalanobis d^2,
and the 2x2 tangent-plane d^2 (built from an orthonormal basis T with
T @ v_hat = 0, H2 = T @ skew(v_hat), R2 = sigma^2 * I2).

Reports max |d2_3x3 - d2_2x2| and the fraction of steps where they differ
by more than 1e-3, across 50 seeds.

Writes results/open_loop_innovation_log.csv (per-seed summary) and .png.
"""
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
import csv
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from mekf_vs_ekf import MEKF, A_of_q, quat_mul, delta_q, error_vector, transition, skew
from config import mu, r_LEO
from magnetometer_model import dipole_moment_inertial, magnetic_field_inertial

HERE = os.path.dirname(os.path.abspath(__file__))
RESULTS = os.path.join(os.path.dirname(HERE), "results")

DEG = np.pi / 180.0
N_SEEDS = 50
TRUE_ERR_DEG = 10.0
SIGMA0_DEG = 10.0  # matched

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


def tangent_basis(v):
    """Orthonormal 2x3 T with T @ v = 0 (spans the plane orthogonal to v)."""
    a = np.array([1.0, 0.0, 0.0]) if abs(v[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    t1 = np.cross(v, a); t1 /= np.linalg.norm(t1)
    t2 = np.cross(v, t1)
    return np.vstack([t1, t2])


def run(seed):
    q_true = np.array([0.0, 0.0, 0.0, 1.0])
    q_hat0 = quat_mul(delta_q(err_axis * TRUE_ERR_DEG * DEG), q_true)
    mekf = MEKF(q_hat0.copy(), sigma0=SIGMA0_DEG * DEG)
    rng = np.random.default_rng(seed)

    diffs = []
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
        noise = rng.normal(0.0, sigma_mag, 3)
        v_meas = v_true_dir + np.cross(noise, v_true_dir)
        v_meas /= np.linalg.norm(v_meas)

        v_pred = A_of_q(mekf.q) @ v_N
        innov = v_meas - v_pred
        H = skew(v_pred)
        S = H @ mekf.P @ H.T + sigma_mag**2 * np.eye(3)
        d2_3x3 = innov @ np.linalg.inv(S) @ innov

        T = tangent_basis(v_pred)
        innov2 = T @ innov
        H2 = T @ H
        S2 = H2 @ mekf.P @ H2.T + sigma_mag**2 * np.eye(2)
        d2_2x2 = innov2 @ np.linalg.inv(S2) @ innov2

        diffs.append(abs(d2_3x3 - d2_2x2))
        mekf.correct(v_meas, v_N, sigma_mag)

    return np.array(diffs)


all_diffs = []
per_seed_max = []
for seed in range(N_SEEDS):
    d = run(seed)
    all_diffs.append(d)
    per_seed_max.append(d.max())
all_diffs = np.concatenate(all_diffs)

max_diff = all_diffs.max()
frac_over = np.mean(all_diffs > 1e-3)

print("=== Open-loop innovation log: 3x3 vs 2x2 tangent-plane d^2 (N=%d seeds, %d steps each) ===" %
      (N_SEEDS, n_steps))
print("max |d2_3x3 - d2_2x2| across all seeds/steps: %.6e" % max_diff)
print("fraction of steps with |diff| > 1e-3: %.6f (%d / %d)" %
      (frac_over, int(np.sum(all_diffs > 1e-3)), len(all_diffs)))
print("mean |diff|: %.6e, median |diff|: %.6e" % (all_diffs.mean(), np.median(all_diffs)))

os.makedirs(RESULTS, exist_ok=True)
with open(os.path.join(RESULTS, "open_loop_innovation_log.csv"), "w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow(["seed", "max_abs_diff"])
    for seed, m in enumerate(per_seed_max):
        writer.writerow([seed, m])

fig, ax = plt.subplots(figsize=(6, 4.5))
ax.hist(all_diffs, bins=60, color="#4C72B0")
ax.axvline(1e-3, color="crimson", ls="--", label="1e-3 threshold")
ax.set_xlabel("|d2_3x3 - d2_2x2|")
ax.set_ylabel("count (all seeds x steps)")
ax.set_title("3x3 vs tangent-plane 2x2 Mahalanobis d^2: max=%.2e, %.4f%% > 1e-3" %
              (max_diff, 100 * frac_over))
ax.legend()
fig.tight_layout()
fig.savefig(os.path.join(RESULTS, "open_loop_innovation_log.png"), dpi=130)
print("Wrote results/open_loop_innovation_log.csv and .png")
