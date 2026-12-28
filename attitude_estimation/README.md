# Attitude Estimation (MEKF)

A Multiplicative Extended Kalman Filter estimating 3-axis spacecraft attitude
from gyro and vector-sensor measurements (magnetometer, sun sensor, earth
sensor, star tracker) -- with a full isolated-subsystem test suite covering
single-vector observability limits, sensor failure modes, and fault-detection
design tradeoffs.

![Mission-mode animation](spacecraft_animation_smooth.gif)

## The MEKF, briefly

The filter tracks a quaternion for the full (large) attitude, and treats the
*error* between true and estimated attitude as a small 3-vector (MRP) instead --
well-behaved near zero, no normalization constraint to fight in the Kalman math.
Each step: **propagate** the quaternion with gyro-measured rate (plus a
random-walk bias state), **predict** the error covariance forward, **update**
against a vector-sensor measurement (nadir, sun, or star-tracker direction) via
the standard EKF gain, then **reset** -- fold the corrected small-angle error
back into the quaternion before the next step.

## Key findings

- **A single-vector sensor's innovation has 2 real degrees of freedom, not 3.**
  `H = [v̂×]` has a null space exactly along `v̂`, coinciding with the measurement
  noise model's own null direction -- a 200-trial Monte Carlo consistency check
  found `E[NIS] = 2`, not the textbook `3`, for every clean single-vector-sensor
  filter here. Traced to the Kalman gain's exact-zero row on that axis.

  ![NIS Monte Carlo consistency](nis_monte_carlo_consistency.png)

- **The "statistically correct" fault gate loses to the simple one.** Mahalanobis
  gating (properly weighted by `S⁻¹`) was tested against a plain Euclidean-norm
  gate on the same disturbance -- Mahalanobis had a *higher* false-rejection rate
  (272/2081 vs. 175/2081), because `S⁻¹` amplifies ordinary noise on the sensor's
  structurally uninformative axis. Re-deriving the correct degrees of freedom and
  projecting out the null axis both failed to close the gap.

  ![Mahalanobis vs Euclidean FDC gate](mahalanobis_vs_euclidean_rejection.png)

- **A single sensor can't detect its own persistent miscalibration.** A fixed
  magnetometer misalignment up to 40x the sensor noise left steady-state NIS
  completely flat (~2.0, same as perfect calibration) -- the filter just absorbs
  a constant bias into the estimate instead of flagging it. A second,
  independent sensor makes the same bias show up as cleanly growing NIS on
  *both* channels: redundancy, not cleverer math on one channel, is what makes
  persistent bias observable at all.

  ![Persistent bias redundancy](persistent_bias_redundancy.png)

Full derivations, worked examples, and numbers: [`ATTITUDE_ESTIMATION_NOTES.md`](ATTITUDE_ESTIMATION_NOTES.md).

## How to Run

```bash
python3 mission_mode.py   # standalone (or `python3 main.py` from the repo root)
pytest -v                 # test suite
```

`config.py` controls orbit parameters, mission-mode thresholds, noise/disturbance
toggles, and the `RW_ENABLED` switch for reaction-wheel actuation.

## Tests

Isolated-subsystem tests per sensor and failure mode: single-vector
observability, bias/dropout/disturbance/contamination injection,
fault-detection gate comparisons, and Monte Carlo NIS consistency checks.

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
