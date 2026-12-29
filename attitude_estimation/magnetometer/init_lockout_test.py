"""
Initialization-lockout experiment (see Appendix B): an under-confident initial
covariance (sigma0 small relative to the true initial attitude error) makes a
residual-based FDC gate (Euclidean or Mahalanobis) reject the filter's own
first correction, which keeps the error from shrinking, which keeps the next
correction looking anomalous too -- a self-sustaining lockout, not steady-state
false-alarm behavior. No MTB disturbance here: this is pure clean-sensor data,
isolating the lockout mechanism from the MTB case study.

Measures, per gate, under a mismatched sigma0=0.5 deg against a true 10 deg
initial error: lockout episode length (consecutive rejected steps from t=0)
and peak attitude error reached during the episode.

Then tests two fixes against the same mismatched initialization:
  - gate-off-during-acquisition: don't gate for the first T_ACQ seconds,
    always correct, then switch the gate on.
  - forced-update-after-K: force a correction after K consecutive rejections,
    regardless of what the gate says, resetting the streak.
"""
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np

from mekf_vs_ekf import MEKF, A_of_q, quat_mul, delta_q, error_vector, transition, skew
from config import mu, r_LEO
from magnetometer_model import dipole_moment_inertial, magnetic_field_inertial

DEG = np.pi / 180.0

i_r0 = np.array([0.0, 1.0, 0.0])
k = np.array([0.3, 0.0, 0.95])
k = k / np.linalg.norm(k)
theta_dot = np.sqrt(mu / r_LEO**3)
period = 2 * np.pi / theta_dot
m_N = dipole_moment_inertial()

def field_vector(t):
    theta = theta_dot * t
    i_r = i_r0 * np.cos(theta) + np.cross(k, i_r0) * np.sin(theta)
    r_N = r_LEO * i_r
    return magnetic_field_inertial(r_N, m_N)

sigma_g = 1e-3
sigma_mag = 0.5 * DEG
MAHA_THRESHOLD_DF3 = 14.1563
err_axis = np.array([1.0, 1.0, 1.0]) / np.sqrt(3)
TRUE_ERR_DEG = 10.0
SIGMA0_MISMATCHED_DEG = 0.5

dt = 5.0
n_steps = int(2 * period / dt)


def run(gate, sigma0_deg=SIGMA0_MISMATCHED_DEG, t_acq=0.0, k_force=None, seed=0):
    """gate: 'euclidean' or 'mahalanobis'. t_acq: seconds of unconditional
    correction at the start (gate-off-during-acquisition fix). k_force: force
    a correction after this many consecutive rejections (None = no fix)."""
    q_true = np.array([0.0, 0.0, 0.0, 1.0])
    q_hat0 = quat_mul(delta_q(err_axis * TRUE_ERR_DEG * DEG), q_true)
    mekf = MEKF(q_hat0.copy(), sigma0=sigma0_deg * DEG)
    rng = np.random.default_rng(seed)

    rejected_hist = []
    err_hist = [np.degrees(np.linalg.norm(error_vector(q_true, mekf.q)))]
    consec = 0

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

        if gate == "euclidean":
            stat, thresh = np.linalg.norm(innov), 3 * np.sqrt(np.trace(S))
        else:
            stat, thresh = innov @ np.linalg.inv(S) @ innov, MAHA_THRESHOLD_DF3

        rejected = (stat > thresh) and (t > t_acq)
        if k_force is not None and consec >= k_force:
            rejected = False  # forced update: override the gate

        if rejected:
            consec += 1
        else:
            consec = 0
            mekf.correct(v_meas, v_N, sigma_mag)

        rejected_hist.append(rejected)
        err_hist.append(np.degrees(np.linalg.norm(error_vector(q_true, mekf.q))))

    rejected_hist = np.array(rejected_hist)
    err_hist = np.array(err_hist)

    # longest run of consecutive rejections starting at step 0 (the lockout episode)
    episode_len = 0
    for v in rejected_hist:
        if v:
            episode_len += 1
        else:
            break
    peak_err = err_hist[:episode_len + 1].max() if episode_len > 0 else err_hist[0]
    total_rejected = int(rejected_hist.sum())
    return episode_len, peak_err, total_rejected, err_hist[-1]


print("=== Lockout episode under mismatched sigma0=%.1f deg (true error %.0f deg) ===" %
      (SIGMA0_MISMATCHED_DEG, TRUE_ERR_DEG))
for gate in ["euclidean", "mahalanobis"]:
    ep_len, peak, total_rej, final_err = run(gate)
    print("  %-12s: lockout episode = %3d steps (%5.0f s), peak error = %6.2f deg, "
          "total rejected = %4d/%d, final error = %.3f deg" %
          (gate, ep_len, ep_len * dt, peak, total_rej, n_steps, final_err))

print("\n=== Fix 1: gate off during acquisition ===")
for t_acq in [100.0, 300.0, 500.0, 1000.0, 1500.0]:
    for gate in ["euclidean", "mahalanobis"]:
        ep_len, peak, total_rej, final_err = run(gate, t_acq=t_acq)
        print("  t_acq=%5.0f s  %-12s: lockout episode = %3d steps, peak error = %6.2f deg, "
              "total rejected = %4d/%d, final error = %.3f deg" %
              (t_acq, gate, ep_len, peak, total_rej, n_steps, final_err))

print("\n=== Fix 2: forced update after K consecutive rejections ===")
for k_force in [1, 2, 3, 5, 10]:
    for gate in ["euclidean", "mahalanobis"]:
        ep_len, peak, total_rej, final_err = run(gate, k_force=k_force)
        print("  K=%2d  %-12s: lockout episode = %3d steps, peak error = %6.2f deg, "
              "total rejected = %4d/%d, final error = %.3f deg" %
              (k_force, gate, ep_len, peak, total_rej, n_steps, final_err))

print("\n=== Reference: matched sigma0=%.0f deg (no mismatch) ===" % TRUE_ERR_DEG)
for gate in ["euclidean", "mahalanobis"]:
    ep_len, peak, total_rej, final_err = run(gate, sigma0_deg=TRUE_ERR_DEG)
    print("  %-12s: lockout episode = %3d steps, peak error = %6.2f deg, "
          "total rejected = %4d/%d, final error = %.3f deg" %
          (gate, ep_len, peak, total_rej, n_steps, final_err))
