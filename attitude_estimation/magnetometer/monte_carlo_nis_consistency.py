"""
Monte Carlo NIS consistency check across the 4 isolated magnetometer failure-mode
tests. Each test's run_trial(seed) runs one full filter simulation with a fresh
noise realization and returns windowed per-step NIS arrays (same windows each test
already used for its own single-run report). This script runs N independent trials
per test, pools the per-step NIS values across all trials within each window, and
compares the pooled mean/spread against the chi-squared(df=2) consistency bound
(expected mean = 2) -- NOT df=3. A single 3-vector measurement's H=[v_hat x] has a
rank-2 null space along v_hat itself, and the tangential noise model (n = eta x v)
shares that exact null direction, so the innovation's component along v_hat is
identically zero by construction -- the real information content, and hence NIS's
true expected value, is 2 degrees of freedom, not 3 (see ATTITUDE_ESTIMATION_NOTES.md
"Process Noise Q -- Derivation and the Monte Carlo NIS Consistency Check" for the
worked derivation). The first version of this script used df=3 and flagged every
clean filter as inconsistent -- that was the wrong target, not a filter bug.

A single trial's windowed mean is itself a noisy estimate -- the whole point of
doing this across many seeds instead of trusting one run.
"""
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import numpy as np
from scipy import stats

import magnetometer_bias_test as bias_test
import magnetometer_ephemeris_error_test as naverr_test
import magnetometer_mtb_contamination_test as mtb_test
import magnetometer_tmi_disturbance_test as tmi_test

DF = 2  # true information content of a single-vector measurement's innovation --
        # NOT the raw 3-vector dimension; see module docstring
EXPECTED = DF


def chi2_bounds(n_samples, df=DF, conf=0.95):
    """95% confidence interval for the MEAN of n_samples iid chi-squared(df)
    variables, via the exact distribution of their sum (chi-squared(df*n)/n)."""
    alpha = 1 - conf
    lo = stats.chi2.ppf(alpha / 2, df * n_samples) / n_samples
    hi = stats.chi2.ppf(1 - alpha / 2, df * n_samples) / n_samples
    return lo, hi


def run_suite(N, seed0=1000):
    """Run N trials of each of the 4 tests, pool NIS per window, report consistency."""
    specs = [
        ("Calibration bias",   bias_test,   ["clean", "biased"], ["steady"]),
        ("Ephemeris/nav error", naverr_test, ["clean", "naverr"], ["steady"]),
        ("MTB contamination",  mtb_test,    ["clean", "mtb"],    ["quiet", "pulse"]),
        ("TMI disturbance",    tmi_test,    ["clean", "tmi"],    ["pre", "post"]),
    ]

    results = {}
    for name, module, filters, windows in specs:
        print("\n=== %s (N=%d trials) ===" % (name, N))
        pooled = {f: {w: [] for w in windows} for f in filters}
        for i in range(N):
            seed = seed0 + i
            out = module.run_trial(seed)
            if windows == ["steady"]:
                # bias/ephemeris run_trial returns flat arrays, not sub-dicts
                for f in filters:
                    pooled[f]["steady"].append(out[f])
            else:
                for f in filters:
                    for w in windows:
                        pooled[f][w].append(out[f][w])

        for f in filters:
            for w in windows:
                samples = np.concatenate(pooled[f][w])
                n = len(samples)
                mean_nis = np.mean(samples)
                lo, hi = chi2_bounds(n)
                consistent = lo <= mean_nis <= hi
                print("  [%s / %s] n_samples=%d (over %d trials) | mean NIS=%.3f | "
                      "95%% bound=[%.3f, %.3f] | %s" %
                      (f, w, n, N, mean_nis, lo, hi,
                       "CONSISTENT" if consistent else "INCONSISTENT"))
                results[(name, f, w)] = (mean_nis, lo, hi, consistent)
    return results


def run_isotropic_control(N, n_steps=500, seed0=5000):
    """Control case: a direct 3-vector measurement with NO unit-norm constraint
    (H=I, full rank, no structural null space) and isotropic 3D noise -- the
    textbook chi-squared(3) case. Contrasts with the 4 unit-vector sensor tests
    above, whose df=2 comes specifically from H=[v_hat x]'s null space plus
    renormalization-induced tangential noise, not from "a magnetometer" in
    general. A raw (non-unit-vector) measurement, or a unit-vector sensor
    whose residual is computed before renormalization, would not have this
    null space and should be chi-squared(3)-consistent instead."""
    sigma_q = 0.05   # process noise std, state random walk
    sigma_r = 0.3    # measurement noise std, isotropic

    nis_all = []
    rng_master = np.random.default_rng(seed0)
    for trial in range(N):
        rng = np.random.default_rng(rng_master.integers(0, 2**31))
        x_true = rng.normal(0, 1, 3)
        x_hat = np.zeros(3)
        P = np.eye(3) * 1.0
        for _ in range(n_steps):
            x_true = x_true + rng.normal(0, sigma_q, 3)
            P = P + sigma_q**2 * np.eye(3)
            z = x_true + rng.normal(0, sigma_r, 3)   # full 3D measurement, no renormalization
            H = np.eye(3)
            R = sigma_r**2 * np.eye(3)
            innov = z - H @ x_hat
            S = H @ P @ H.T + R
            nis = innov @ np.linalg.inv(S) @ innov
            nis_all.append(nis)
            K = P @ H.T @ np.linalg.inv(S)
            x_hat = x_hat + K @ innov
            P = (np.eye(3) - K @ H) @ P
    nis_all = np.array(nis_all)
    mean_nis = np.mean(nis_all)
    lo, hi = chi2_bounds(len(nis_all), df=3)
    consistent = lo <= mean_nis <= hi
    print("\n=== Isotropic control: direct 3D measurement, H=I, no unit-norm constraint (N=%d trials) ===" % N)
    print("  mean NIS=%.3f | 95%% chi2(df=3) bound=[%.3f, %.3f] | %s" %
          (mean_nis, lo, hi, "CONSISTENT" if consistent else "INCONSISTENT"))
    return mean_nis, lo, hi, consistent


if __name__ == "__main__":
    print("#" * 70)
    print("# Validation pass: N=3 (sanity check the code runs correctly)")
    print("#" * 70)
    run_suite(N=3)

    print("\n" + "#" * 70)
    print("# Full run: N=200")
    print("#" * 70)
    results = run_suite(N=200)

    print("\n" + "=" * 70)
    print("SUMMARY")
    print("=" * 70)
    n_inconsistent = sum(1 for v in results.values() if not v[3])
    print("%d/%d (test, filter, window) combinations flagged INCONSISTENT at 95%% confidence" %
          (n_inconsistent, len(results)))
    for (name, f, w), (mean_nis, lo, hi, consistent) in results.items():
        if not consistent:
            print("  INCONSISTENT: %s / %s / %s -- mean NIS=%.3f, bound=[%.3f, %.3f]" %
                  (name, f, w, mean_nis, lo, hi))
