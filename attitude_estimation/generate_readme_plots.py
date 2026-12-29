"""
Generates the 3 key-findings plots embedded in README.md, from the project's
actual test code (not synthetic illustration data):

1. nis_monte_carlo_consistency.png -- monte_carlo_nis_consistency.run_suite(),
   clean-filter mean NIS across the 4 magnetometer failure-mode tests, vs the
   textbook df=3 expectation and the actual df=2 bound derived in
   ATTITUDE_ESTIMATION_NOTES.md.
2. mahalanobis_vs_euclidean_rejection.png -- re-runs
   magnetometer_mtb_contamination_test.py twice (P0 matched to the true
   initial error, and under-confident) and plots the false-rejection counts
   for both gates in both cases: gate choice doesn't matter, P0 does.
3. persistent_bias_redundancy.png -- steady-state NIS vs injected magnetometer
   bias, single-sensor (flat) vs with an added independent sun sensor
   (climbing). Table transcribed from ATTITUDE_ESTIMATION_NOTES.md's
   "Adding a second, independent, unbiased sensor" section (not re-run here --
   no standalone script backs that scenario yet).
4. mode_switch_timeline.png -- mission-mode's actual mode schedule
   (log_control_on_estimate.csv) over the one-orbit run, with the real
   control-tracking-error peak near each mode switch marked, supporting the
   Section 5 claim that large transients coincide with mode switches.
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

    # control case: direct 3D measurement, H=I, no unit-norm constraint -- should be
    # chi2(3)-consistent, demonstrating df=2 is specific to unit-vector sensors, not
    # a general "textbook is wrong" claim.
    iso_mean, iso_lo, iso_hi, _ = mc.run_isotropic_control(N=50)
    labels.append("Isotropic control\n(direct 3D, H=I)")
    means.append(iso_mean)
    los.append(iso_lo)
    his.append(iso_hi)

    errs = [[m - lo for m, lo in zip(means, los)], [hi - m for m, hi in zip(means, his)]]
    colors = ["#4C72B0"] * 4 + ["#55A868"]

    fig, ax = plt.subplots(figsize=(7.5, 4.5))
    x = np.arange(len(labels))
    ax.bar(x, means, yerr=errs, capsize=5, color=colors, width=0.5,
           label="Clean-filter mean NIS (95% CI)")
    ax.axhline(2.0, color="k", ls="--", lw=1.5, label="chi2(2): dof of a rank-2 (unit-vector) innovation")
    ax.axhline(3.0, color="crimson", ls="--", lw=1.5, label="chi2(3): dof of a full-rank 3-D innovation")
    ax.set_xticks(x)
    ax.set_xticklabels(labels, rotation=15, ha="right")
    ax.set_ylabel("Mean NIS")
    ax.set_title("E[NIS]=2 for unit-vector sensors specifically, not df=3 in general\n(N=50 trials/case)")
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(RESULTS, "nis_monte_carlo_consistency.png"), dpi=130)
    plt.close(fig)


def plot_mahalanobis_vs_euclidean():
    """Runs magnetometer_mtb_contamination_test.py twice: once with sigma0 matched
    to the true 10 deg initial error (the honest case), once with an under-confident
    sigma0=0.5 deg (MTB_SIGMA0_DEG env override). Both gates behave identically in
    both cases -- the comparison that matters is matched vs. under-confident P0, not
    Euclidean vs. Mahalanobis."""
    def run(sigma0_deg):
        env = dict(os.environ, MTB_SIGMA0_DEG=str(sigma0_deg))
        out = subprocess.run(
            [sys.executable, "magnetometer_mtb_contamination_test.py"],
            cwd=os.path.join(HERE, "magnetometer"), capture_output=True, text=True, timeout=120, env=env,
        ).stdout
        euclid = re.search(r"Euclidean .*?(\d+)/(\d+) false rejections", out)
        maha = re.search(r"Mahalanobis .*?(\d+)/(\d+) false rejections", out)
        e_n, e_total = int(euclid.group(1)), int(euclid.group(2))
        m_n, m_total = int(maha.group(1)), int(maha.group(2))
        return 100 * e_n / e_total, 100 * m_n / m_total, e_total

    e_matched, m_matched, total = run(10.0)
    e_mismatched, m_mismatched, _ = run(0.5)

    fig, ax = plt.subplots(figsize=(6.5, 4.5))
    x = np.arange(2)
    width = 0.35
    bars1 = ax.bar(x - width / 2, [e_matched, e_mismatched], width, label="Euclidean", color="#55A868")
    bars2 = ax.bar(x + width / 2, [m_matched, m_mismatched], width, label="Mahalanobis", color="#C44E52")
    for bars in (bars1, bars2):
        for b in bars:
            ax.text(b.get_x() + b.get_width() / 2, b.get_height() + 0.3,
                    "%.1f%%" % b.get_height(), ha="center", fontsize=9)
    ax.set_xticks(x)
    ax.set_xticklabels(["P0 matched to true\ninitial error (10°)", "P0 under-confident\n(0.5° vs. true 10°)"])
    ax.set_ylabel("False-rejection rate outside the pulse [%]")
    ax.set_title("Matched P0: no false rejections, either gate.\nMismatched P0: one lockout episode, longer under Mahalanobis.")
    ax.legend()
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


def plot_mode_switch_timeline():
    import pandas as pd

    log_path = os.path.join(HERE, "log_control_on_estimate.csv")
    df = pd.read_csv(log_path, usecols=["time", "mode", "attitudeError_0", "attitudeError_1", "attitudeError_2"])
    t = df["time"].values
    mode = df["mode"].values
    ae = df[["attitudeError_0", "attitudeError_1", "attitudeError_2"]].values
    ang = np.degrees(4 * np.arctan(np.linalg.norm(ae, axis=1)))

    labels = {0: "INIT", 1: "SUN", 2: "NADIR", 3: "COMMS"}
    colors = {0: "#999999", 1: "#F1A208", 2: "#4C72B0", 3: "#55A868"}

    switch_idx = np.where(np.diff(mode) != 0)[0]
    bounds = [0] + [t[i + 1] for i in switch_idx] + [t[-1]]
    segs = [mode[0]] + [mode[i + 1] for i in switch_idx]

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8, 3.2), sharex=True,
                                     gridspec_kw={"height_ratios": [1, 2.2]})
    for lo, hi, m in zip(bounds[:-1], bounds[1:], segs):
        ax1.axvspan(lo, hi, color=colors[m], alpha=0.85)
        ax1.text((lo + hi) / 2, 0.5, labels[m], ha="center", va="center", fontsize=8)
    ax1.set_yticks([])
    ax1.set_ylim(0, 1)
    ax1.set_title("Mission mode over one orbit, with control-tracking-error peaks at each switch")

    ax2.plot(t, ang, lw=0.6, color="#333333")
    for st in bounds[1:-1]:
        window = (t >= st) & (t <= st + 300)
        pk_t = t[window][np.argmax(ang[window])]
        pk_v = ang[window].max()
        ax2.plot(pk_t, pk_v, "o", color="crimson", ms=4)
        ax2.annotate("%.0f deg" % pk_v, (pk_t, pk_v), textcoords="offset points",
                     xytext=(4, 4), fontsize=7, color="crimson")
        ax2.axvline(st, color="k", lw=0.5, ls=":")
    ax2.set_xlabel("Time [s]")
    ax2.set_ylabel("Control-tracking\nerror [deg]")
    fig.tight_layout()
    fig.savefig(os.path.join(RESULTS, "mode_switch_timeline.png"), dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    plot_nis_consistency()
    plot_mahalanobis_vs_euclidean()
    plot_persistent_bias_redundancy()
    plot_mode_switch_timeline()
    print("wrote nis_monte_carlo_consistency.png, mahalanobis_vs_euclidean_rejection.png, "
          "persistent_bias_redundancy.png, mode_switch_timeline.png")
