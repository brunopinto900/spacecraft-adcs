"""
Generates the 3 key-findings plots embedded in README.md, from the project's
actual test code (not synthetic illustration data):

1. nis_monte_carlo_consistency.png -- monte_carlo_nis_consistency.run_suite(),
   clean-filter mean NIS across the 4 magnetometer failure-mode tests, vs the
   textbook df=3 expectation and the actual df=2 bound derived in
   ATTITUDE_ESTIMATION_NOTES.md.
2. mahalanobis_vs_euclidean_rejection.png -- re-runs
   magnetometer_mtb_contamination_test.py's single scenario and plots its
   printed false-rejection counts (Euclidean vs Mahalanobis gate).
3. persistent_bias_redundancy.png -- steady-state NIS vs injected magnetometer
   bias, single-sensor (flat) vs with an added independent sun sensor
   (climbing). Table transcribed from ATTITUDE_ESTIMATION_NOTES.md's
   "Adding a second, independent, unbiased sensor" section (not re-run here --
   no standalone script backs that scenario yet).
"""
import os
import re
import subprocess
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
RESULTS = os.path.join(HERE, "results")
os.makedirs(RESULTS, exist_ok=True)
sys.path.insert(0, os.path.join(HERE, "magnetometer"))


def plot_nis_consistency():
    import monte_carlo_nis_consistency as mc

    results = mc.run_suite(N=50)
    # one representative "clean" window per test -- the steady-state / quiet /
    # post-transient window each test already uses for its own report
    picks = [
        ("Calibration bias", "clean", "steady"),
        ("Ephemeris/nav error", "clean", "steady"),
        ("MTB contamination", "clean", "quiet"),
        ("TMI disturbance", "clean", "post"),
    ]
    labels = [p[0] for p in picks]
    means = [results[p][0] for p in picks]
    los = [results[p][1] for p in picks]
    his = [results[p][2] for p in picks]
    errs = [[m - lo for m, lo in zip(means, los)], [hi - m for m, hi in zip(means, his)]]

    fig, ax = plt.subplots(figsize=(7, 4.5))
    x = np.arange(len(labels))
    ax.bar(x, means, yerr=errs, capsize=5, color="#4C72B0", width=0.5, label="Clean-filter mean NIS (95% CI)")
    ax.axhline(2.0, color="k", ls="--", lw=1.5, label="df=2 (actual, this project)")
    ax.axhline(3.0, color="crimson", ls="--", lw=1.5, label="df=3 (textbook, wrong here)")
    ax.set_xticks(x)
    ax.set_xticklabels(labels, rotation=15, ha="right")
    ax.set_ylabel("Mean NIS")
    ax.set_title("Single-vector-sensor NIS consistency: E[NIS]=2, not 3 (N=50 trials/test)")
    ax.legend(fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(RESULTS, "nis_monte_carlo_consistency.png"), dpi=130)
    plt.close(fig)


def plot_mahalanobis_vs_euclidean():
    out = subprocess.run(
        [sys.executable, "magnetometer_mtb_contamination_test.py"],
        cwd=os.path.join(HERE, "magnetometer"), capture_output=True, text=True, timeout=120,
    ).stdout
    euclid = re.search(r"Euclidean .*?(\d+)/(\d+) false rejections", out)
    maha = re.search(r"Mahalanobis .*?(\d+)/(\d+) false rejections", out)
    e_n, e_total = int(euclid.group(1)), int(euclid.group(2))
    m_n, m_total = int(maha.group(1)), int(maha.group(2))

    fig, ax = plt.subplots(figsize=(5.5, 4.5))
    bars = ax.bar(["Euclidean\n(simple)", "Mahalanobis\n(\"statistically correct\")"],
                   [100 * e_n / e_total, 100 * m_n / m_total],
                   color=["#55A868", "#C44E52"])
    for b, n, total in zip(bars, [e_n, m_n], [e_total, m_total]):
        ax.text(b.get_x() + b.get_width() / 2, b.get_height() + 0.3,
                "%d/%d" % (n, total), ha="center", fontsize=10)
    ax.set_ylabel("False-rejection rate outside the pulse [%]")
    ax.set_title("FDC gate comparison,\nsame MTB-contamination disturbance")
    fig.tight_layout()
    fig.savefig(os.path.join(RESULTS, "mahalanobis_vs_euclidean_rejection.png"), dpi=130)
    plt.close(fig)


def plot_persistent_bias_redundancy():
    # Transcribed from ATTITUDE_ESTIMATION_NOTES.md -- "Adding a second,
    # independent, unbiased sensor makes the bias observable again."
    bias_deg = np.array([0.0, 0.5, 2.5, 5.0, 10.0, 20.0])
    mag_nis_two_sensor = np.array([2.028, 2.116, 4.232, 11.098, 40.469, 173.350])
    single_sensor_nis = np.full_like(bias_deg, 2.0)  # stays flat regardless of bias

    fig, ax = plt.subplots(figsize=(6.5, 4.5))
    ax.plot(bias_deg, single_sensor_nis, "o--", color="crimson",
             label="Single sensor (magnetometer only) -- stays flat")
    ax.plot(bias_deg, mag_nis_two_sensor, "o-", color="#4C72B0",
             label="Magnetometer NIS, with an added independent sun sensor")
    ax.set_xlabel("Injected magnetometer bias [deg]")
    ax.set_ylabel("Steady-state NIS")
    ax.set_yscale("log")
    ax.set_title("Persistent bias is invisible to one sensor, visible to two")
    ax.legend(fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(RESULTS, "persistent_bias_redundancy.png"), dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    plot_nis_consistency()
    plot_mahalanobis_vs_euclidean()
    plot_persistent_bias_redundancy()
    print("wrote nis_monte_carlo_consistency.png, mahalanobis_vs_euclidean_rejection.png, "
          "persistent_bias_redundancy.png")
