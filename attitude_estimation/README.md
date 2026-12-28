# Attitude Estimation (MEKF)

This directory holds both halves of the estimation layer: orbit propagation
and mission-mode switching (`mission_mode.py`, see the [root README](../README.md)
for the mission-mode animation), and the Multiplicative EKF that estimates
3-axis spacecraft attitude from gyro and vector-sensor measurements
(magnetometer, sun sensor, earth sensor, star tracker) -- with a full
isolated-subsystem test suite covering single-vector observability limits,
sensor failure modes, and fault-detection design tradeoffs.

## Key findings

- **A single-vector sensor's innovation has 2 real degrees of freedom, not 3.**
  `H = [v̂×]` has a null space exactly along `v̂`, coinciding with the measurement
  noise model's own null direction -- a 50-trial Monte Carlo consistency check
  found `E[NIS] = 2`, not the textbook `3`, for every clean single-vector-sensor
  filter here. Traced to the Kalman gain's exact-zero row on that axis.

  <p align="center"><img src="results/nis_monte_carlo_consistency.png" alt="NIS Monte Carlo consistency" width="600"></p>

- **The "statistically correct" fault gate loses to the simple one.** Mahalanobis
  gating (properly weighted by `S⁻¹`) was tested against a plain Euclidean-norm
  gate on the same disturbance -- Mahalanobis had a *higher* false-rejection rate
  (272/2081 vs. 175/2081), because `S⁻¹` amplifies ordinary noise on the sensor's
  structurally uninformative axis. Re-deriving the correct degrees of freedom and
  projecting out the null axis both failed to close the gap.

  <p align="center"><img src="results/mahalanobis_vs_euclidean_rejection.png" alt="Mahalanobis vs Euclidean FDC gate" width="500"></p>

- **A single sensor can't detect its own persistent miscalibration.** A fixed
  magnetometer misalignment up to 40x the sensor noise left steady-state NIS
  completely flat (~2.0, same as perfect calibration) -- the filter just absorbs
  a constant bias into the estimate instead of flagging it. A second,
  independent sensor makes the same bias show up as cleanly growing NIS on
  *both* channels: redundancy, not cleverer math on one channel, is what makes
  persistent bias observable at all.

  <p align="center"><img src="results/persistent_bias_redundancy.png" alt="Persistent bias redundancy" width="600"></p>

Full derivations, worked examples, and numbers: [`ATTITUDE_ESTIMATION_NOTES.md`](ATTITUDE_ESTIMATION_NOTES.md).

## The MEKF, briefly

The filter tracks a quaternion for the full (large) attitude, and treats the
*error* between true and estimated attitude as a small 3-vector (MRP) instead --
well-behaved near zero, no normalization constraint to fight in the Kalman math.
Each step: **propagate** the quaternion with gyro-measured rate (plus a
random-walk bias state), **predict** the error covariance forward, **update**
against a vector-sensor measurement (nadir, sun, or star-tracker direction) via
the standard EKF gain, then **reset** -- fold the corrected small-angle error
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
naming -- not pytest tests) are standalone, run individually, e.g.
`python3 magnetometer/magnetometer_bias_test.py`: single-vector observability,
bias/dropout/disturbance/contamination injection, fault-detection gate
comparisons, and Monte Carlo NIS consistency checks.

## References

- Crassidis, J. L., & Markley, F. L. *Fundamentals of Spacecraft Attitude
  Determination and Control*. Springer, 2014.
- Andrews, S. F., Bilanow, S. "Recent Flight Results of the TRMM Kalman Filter."
  NASA Goddard -- real-flight precedent for several failure modes and fixes
  modeled here (TAM alignment bug, MTB contamination, residual-tolerance FDC).

---

See the [repo root README](../README.md) for how to run the mission-mode demo,
and [`reaction_wheels/README.md`](../reaction_wheels/README.md) for the
actuation layer this estimator drives.
