"""
Monte Carlo version of mekf_earth_sensor_dropout_test.py (Part 2, item G).
Reuses run_scenario() from that script unchanged (import, not copy/modify),
50 seeds each for the static and nadir-pointing cases, and reports mean/std
of the per-axis error at dropout end, +500 s, and end of run.

Checks the report's text claim ("the static spacecraft's error grows on all
three axes... single seed: b2 dominates, so the per-axis ordering is
seed-dependent") against the actual seed-to-seed spread.

Writes results/earth_sensor_dropout_monte_carlo.csv.
"""
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import csv
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import mekf_earth_sensor_dropout_test as base

N_SEEDS = 50
SAMPLE_TIMES = [base.dropout_end, base.dropout_end + 500, None]  # None = end of run
LABELS = ["dropout end (t=%.0fs)" % base.dropout_end,
          "+500s (t=%.0fs)" % (base.dropout_end + 500),
          "end of run"]


def collect(nadir_pointing):
    samples = {label: [] for label in LABELS}
    for seed in range(N_SEEDS):
        t_hist, err = base.run_scenario(nadir_pointing=nadir_pointing, seed=seed)
        for t, label in zip(SAMPLE_TIMES, LABELS):
            tt = t_hist[-1] if t is None else t
            samples[label].append(base.sample(t_hist, err, tt))
    return {label: np.array(v) for label, v in samples.items()}


rows = []
print("=== Earth-sensor dropout Monte Carlo (N=%d seeds) ===" % N_SEEDS)
for scenario_label, nadir_pointing in [("Static", False), ("Nadir-pointing", True)]:
    samples = collect(nadir_pointing)
    print("\n%s spacecraft:" % scenario_label)
    for label in LABELS:
        arr = samples[label]  # (N_SEEDS, 3)
        mean = arr.mean(axis=0)
        std = arr.std(axis=0)
        print("  %-22s  mean b1/b2/b3=%7.4f/%7.4f/%7.4f  std b1/b2/b3=%7.4f/%7.4f/%7.4f" %
              (label, mean[0], mean[1], mean[2], std[0], std[1], std[2]))
        rows.append(dict(scenario=scenario_label, window=label,
                          mean_b1=mean[0], mean_b2=mean[1], mean_b3=mean[2],
                          std_b1=std[0], std_b2=std[1], std_b3=std[2], n_seeds=N_SEEDS))

    # check the report's specific claim: does b2 dominate at dropout end for ALL seeds,
    # or is the per-axis ordering seed-dependent (sign/magnitude varies)?
    arr = samples[LABELS[0]]
    abs_arr = np.abs(arr)
    dominant_axis = np.argmax(abs_arr, axis=1)
    counts = np.bincount(dominant_axis, minlength=3)
    print("  Dominant |error| axis at dropout end, across %d seeds: b1=%d b2=%d b3=%d" %
          (N_SEEDS, counts[0], counts[1], counts[2]))

HERE = os.path.dirname(os.path.abspath(__file__))
RESULTS = os.path.join(os.path.dirname(HERE), "results")
os.makedirs(RESULTS, exist_ok=True)
with open(os.path.join(RESULTS, "earth_sensor_dropout_monte_carlo.csv"), "w", newline="") as f:
    writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
    writer.writeheader()
    writer.writerows(rows)
print("\nWrote results/earth_sensor_dropout_monte_carlo.csv")
