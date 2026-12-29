"""
Part 2, item B: empirical vs. nominal false-alarm rate. A clean,
always-correcting magnetometer filter (matched initial covariance, 50
seeds), logging the Euclidean statistic (|innov|, threshold 3*sqrt(tr(S))),
the 3x3 Mahalanobis d^2 (df=3 threshold 14.16 and df=2 threshold 11.83),
and the tangent-plane 2x2 d^2 (true df=2 statistic, built the same way as
open_loop_innovation_log.py). Reports empirical false-alarm counts vs.
nominal rates computed from the actual distribution, the mean NIS of each
statistic, and a KS test of the 2x2 statistic against chi2(df=2).

Writes results/empirical_vs_nominal_far.csv.
"""
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
from scipy import stats
import csv

from mekf_vs_ekf import MEKF, A_of_q, quat_mul, delta_q, transition, skew
from config import mu, r_LEO
from magnetometer_model import dipole_moment_inertial, magnetic_field_inertial

HERE = os.path.dirname(os.path.abspath(__file__))
RESULTS = os.path.join(os.path.dirname(HERE), "results")

DEG = np.pi / 180.0
N_SEEDS = 50
TRUE_ERR_DEG = 10.0
SIGMA0_DEG = 10.0  # matched
MAHA_DF3 = 14.1563
MAHA_DF2 = stats.chi2.ppf(0.9973, df=2)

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


def tangent_basis(v):
    a = np.array([1.0, 0.0, 0.0]) if abs(v[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    t1 = np.cross(v, a); t1 /= np.linalg.norm(t1)
    t2 = np.cross(v, t1)
    return np.vstack([t1, t2])


def run(seed):
    q_true = np.array([0.0, 0.0, 0.0, 1.0])
    q_hat0 = quat_mul(delta_q(err_axis * TRUE_ERR_DEG * DEG), q_true)
    mekf = MEKF(q_hat0.copy(), sigma0=SIGMA0_DEG * DEG)
    rng = np.random.default_rng(seed)

    euclid_resid, euclid_thresh = [], []
    d2_3x3, d2_2x2 = [], []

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

        euclid_resid.append(np.linalg.norm(innov))
        euclid_thresh.append(3 * np.sqrt(np.trace(S)))
        d2_3x3.append(innov @ np.linalg.inv(S) @ innov)

        T = tangent_basis(v_pred)
        innov2 = T @ innov
        S2 = T @ H @ mekf.P @ H.T @ T.T + sigma_mag**2 * np.eye(2)
        d2_2x2.append(innov2 @ np.linalg.inv(S2) @ innov2)

        mekf.correct(v_meas, v_N, sigma_mag)

    return (np.array(euclid_resid), np.array(euclid_thresh),
            np.array(d2_3x3), np.array(d2_2x2))


all_resid, all_thresh, all_d3, all_d2 = [], [], [], []
for seed in range(N_SEEDS):
    r, th, d3, d2 = run(seed)
    all_resid.append(r[warmup_steps:]); all_thresh.append(th[warmup_steps:])
    all_d3.append(d3[warmup_steps:]); all_d2.append(d2[warmup_steps:])
all_resid = np.concatenate(all_resid); all_thresh = np.concatenate(all_thresh)
all_d3 = np.concatenate(all_d3); all_d2 = np.concatenate(all_d2)
N = len(all_resid)

NOMINAL_FAR = 1 - 0.9973  # 0.27%

far_euclid = np.mean(all_resid > all_thresh)
far_maha_df3 = np.mean(all_d3 > MAHA_DF3)
far_maha_df2 = np.mean(all_d3 > MAHA_DF2)  # 3x3 stat against the df=2 threshold
far_2x2_df2 = np.mean(all_d2 > MAHA_DF2)   # true tangent-plane stat, matching threshold

ks_stat, ks_p = stats.kstest(all_d2, lambda x: stats.chi2.cdf(x, df=2))

print("=== Empirical vs. nominal false-alarm rate (N=%d seeds, %d steady-state steps) ===" % (N_SEEDS, N))
print("Nominal target FAR (0.9973 quantile): %.5f" % NOMINAL_FAR)
print("  Euclidean (3*sqrt(tr(S))):                 empirical FAR = %.5f (%d/%d)" %
      (far_euclid, int(np.sum(all_resid > all_thresh)), N))
print("  Mahalanobis 3x3, chi2(3) thresh=%.2f:       empirical FAR = %.5f (%d/%d)" %
      (MAHA_DF3, far_maha_df3, int(np.sum(all_d3 > MAHA_DF3)), N))
print("  Mahalanobis 3x3, chi2(2) thresh=%.2f:       empirical FAR = %.5f (%d/%d)" %
      (MAHA_DF2, far_maha_df2, int(np.sum(all_d3 > MAHA_DF2)), N))
print("  Tangent-plane 2x2, chi2(2) thresh=%.2f:     empirical FAR = %.5f (%d/%d)" %
      (MAHA_DF2, far_2x2_df2, int(np.sum(all_d2 > MAHA_DF2)), N))
print()
print("Mean NIS: 3x3 d2 = %.4f, 2x2 tangent-plane d2 = %.4f (expect 2.0 for both, structurally)" %
      (all_d3.mean(), all_d2.mean()))
print("KS test of 2x2 d2 against chi2(df=2): D=%.4f, p=%.4f (%s)" %
      (ks_stat, ks_p, "reject H0 (not chi2(2))" if ks_p < 0.05 else "fail to reject (consistent with chi2(2))"))

os.makedirs(RESULTS, exist_ok=True)
with open(os.path.join(RESULTS, "empirical_vs_nominal_far.csv"), "w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow(["gate", "nominal_far", "empirical_far", "n_exceed", "n_total"])
    writer.writerow(["euclidean", NOMINAL_FAR, far_euclid, int(np.sum(all_resid > all_thresh)), N])
    writer.writerow(["mahalanobis_3x3_df3", NOMINAL_FAR, far_maha_df3, int(np.sum(all_d3 > MAHA_DF3)), N])
    writer.writerow(["mahalanobis_3x3_df2thresh", NOMINAL_FAR, far_maha_df2, int(np.sum(all_d3 > MAHA_DF2)), N])
    writer.writerow(["tangent_2x2_df2", NOMINAL_FAR, far_2x2_df2, int(np.sum(all_d2 > MAHA_DF2)), N])
    writer.writerow(["mean_nis_3x3", "", all_d3.mean(), "", N])
    writer.writerow(["mean_nis_2x2", "", all_d2.mean(), "", N])
    writer.writerow(["ks_stat_2x2_vs_chi2_2", "", ks_stat, "p=%.4f" % ks_p, N])
print("Wrote results/empirical_vs_nominal_far.csv")
