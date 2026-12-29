# Attitude Estimation (MEKF)

This directory holds both halves of the estimation layer: orbit propagation
and mission-mode switching (`mission_mode.py`, see the [root README](../README.md)
for the mission-mode animation), and the Multiplicative EKF that estimates
3-axis spacecraft attitude from gyro and vector-sensor measurements
(magnetometer, sun sensor, earth sensor, star tracker), with a full
isolated-subsystem test suite covering single-vector observability limits,
sensor failure modes, and fault-detection design tradeoffs.

## Key findings

- **A single *unit-vector* sensor's innovation has 2 real degrees of freedom rather than 3.**
  `H = [v̂×]` has a null space exactly along `v̂`, coinciding with the measurement
  noise model's own null direction. A 50-trial Monte Carlo consistency check
  found `E[NIS] = 2` instead of the textbook `3`, for every clean unit-vector-sensor
  filter here. Traced to the Kalman gain's exact-zero row on that axis. This is
  specific to unit-vector measurements, as opposed to "textbook `df=3` is wrong" in
  general: a control case with a direct (non-unit-vector) 3D measurement and no
  structural null space gives mean NIS `= 3.013`, consistent with `df=3`.

  <p align="center"><img src="results/nis_monte_carlo_consistency.png" alt="NIS Monte Carlo consistency" width="600"></p>

- **The "statistically correct" fault gate buys nothing here: initial covariance does.**
  Mahalanobis gating (properly weighted by `S⁻¹`) and a plain Euclidean-norm gate
  reject identically on the same disturbance once the filter's initial covariance
  matches its true initial attitude error: 0/2081 false rejections, both gates.
  An overconfident initial covariance locks either gate out of its own first
  correction for ~1400 s straight (175/2081 Euclidean, 272/2081 Mahalanobis),
  one shared lockout episode rather than steady-state gate behavior.

  <p align="center"><img src="results/mahalanobis_vs_euclidean_rejection.png" alt="Mahalanobis vs Euclidean FDC gate" width="500"></p>

- **A single sensor can't detect its own persistent miscalibration**, a known
  observability result (a constant bias and a constant attitude offset look
  identical to one vector measurement), confirmed concretely here: a fixed
  magnetometer misalignment up to 40x the sensor noise left steady-state NIS
  completely flat (~2.0, same as perfect calibration). The filter just absorbs
  a constant bias into the estimate instead of flagging it. A second,
  independent sensor makes the same bias show up as cleanly growing NIS on
  *both* channels: redundancy, rather than cleverer math on one channel, is what makes
  persistent bias observable at all.

  <p align="center"><img src="results/persistent_bias_redundancy.png" alt="Persistent bias redundancy" width="600"></p>

Full derivations, worked examples, and numbers: see [`report/REPORT.md`](../report/REPORT.md), Appendices A-H.

**Reproducibility.** Every test script above seeds its own RNG explicitly
(`np.random.default_rng(0)` for the single-run numbers quoted in the report,
a per-trial seed for Monte Carlo sweeps). No unseeded randomness anywhere
in this directory. Each key finding's figure is regenerated directly from
its source script by [`generate_readme_plots.py`](generate_readme_plots.py),
not hand-plotted:

| Finding | Script | Seed |
|---|---|---|
| NIS = 2 (+ isotropic control) | `magnetometer/monte_carlo_nis_consistency.py` | per-trial, seed0=1000 (unit-vector cases), seed0=5000 (isotropic control) |
| Mahalanobis vs. Euclidean | `magnetometer/magnetometer_mtb_contamination_test.py` | 0 (single run), `MTB_SIGMA0_DEG` env selects matched/mismatched P0 |
| Lockout episode + fixes | `magnetometer/init_lockout_test.py` | 0 |
| Persistent bias redundancy | `magnetometer/magnetometer_bias_test.py` | 0 |

## The MEKF, briefly

The filter tracks a quaternion for the full (large) attitude, and treats the
*error* between true and estimated attitude as a small 3-vector (MRP) instead --
well-behaved near zero, no normalization constraint to fight in the Kalman math.
Each step: **propagate** the quaternion with gyro-measured rate (plus a
random-walk bias state), **predict** the error covariance forward, **update**
against a vector-sensor measurement (nadir, sun, or star-tracker direction) via
the standard EKF gain, then **reset**: fold the corrected small-angle error
back into the quaternion before the next step.

## How to Run

```bash
python3 mission_mode.py   # orbit propagation, mode switching, MEKF-driven control
                          # (or `python3 main.py` from the repo root)
pytest -v                 # automated unit tests (orbit/frame math, quaternion convention)
```

`config.py` controls orbit parameters, mission-mode thresholds, noise/disturbance
toggles, and the `RW_ENABLED` switch for reaction-wheel actuation.

## Tests

`pytest -v` collects the automated unit tests from `tests/`: orbital-frame
orthonormality/continuity, Hill-frame axis definitions, angle wrapping,
quaternion convention. Generated plots and figures live in `results/`.

The sensor failure-mode and fault-detection scripts (`*_test.py`, reversed
naming, as opposed to pytest tests) are standalone, run individually, e.g.
`python3 magnetometer/magnetometer_bias_test.py`: single-vector observability,
bias/dropout/disturbance/contamination injection, fault-detection gate
comparisons, and Monte Carlo NIS consistency checks.

## References

- Crassidis, J. L., & Markley, F. L. *Fundamentals of Spacecraft Attitude
  Determination and Control*. Springer, 2014.
- Andrews, S. F., Bilanow, S. "Recent Flight Results of the TRMM Kalman Filter."
  NASA Goddard: real-flight precedent for several failure modes and fixes
  modeled here (TAM alignment bug, MTB contamination, residual-tolerance FDC).

---

See the [repo root README](../README.md) for how to run the mission-mode demo,
and [`reaction_wheels/README.md`](../reaction_wheels/README.md) for the
actuation layer this estimator drives.
