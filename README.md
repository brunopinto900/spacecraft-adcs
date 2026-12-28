# Spacecraft ADCS

A from-scratch spacecraft Attitude Determination and Control System, built in three
layers: an actuator-level control demo (reaction wheels), an estimation-level demo
(Multiplicative EKF sensor fusion), and a mission-mode integration of orbit
propagation, mode switching, and closed-loop MEKF-driven control.

![Mission-mode animation](attitude_estimation/spacecraft_animation_smooth.gif)

## How to Run

```bash
pip install numpy pandas matplotlib scipy
python3 main.py                              # mission mode (orbit + MEKF estimation + reaction wheels)
python3 attitude_estimation/mission_mode.py  # same thing, run directly
python3 reaction_wheels/demo.py              # standalone reaction-wheel actuator demo
```

## Structure

This repo is three independent-but-complementary projects, each runnable and
documented on its own, plus one integration point:

- **`main.py`** (this directory) -- mission mode: orbit propagation with mode
  switching (sun-pointing / nadir-pointing / comms), controlled off a live MEKF
  attitude estimate instead of ground truth. Thin entry point into
  `attitude_estimation/mission_mode.py`.
- **[`attitude_estimation/`](attitude_estimation/README.md)** -- the estimation
  layer. A Multiplicative EKF estimating attitude from magnetometer, sun sensor,
  earth sensor, and star tracker models, with a full isolated-subsystem test suite:
  single-vector observability limits, sensor failure modes (bias, dropout,
  disturbance, contamination), fault-detection gate comparisons, and Monte Carlo
  consistency testing. Run its own demo with `python3 attitude_estimation/mission_mode.py`.
- **[`reaction_wheels/`](reaction_wheels/README.md)** -- the actuation layer. Cascaded
  quaternion attitude control, reaction wheel pyramid torque allocation,
  saturation handling, and a wheel-failure fault-tolerance demo. Deterministic,
  no estimation involved -- isolates the control law and actuator model on their
  own. Run with `python3 reaction_wheels/demo.py`.

The mission-mode control loop allocates its commanded torque to the reaction-wheel
pyramid (saturation and misalignment included) rather than applying an idealized
torque directly. Spacecraft mass/inertia and wheel sizing are shared between
`attitude_estimation/` and `reaction_wheels/` via the repo-root `spacecraft_params.py`.

**Quaternion convention note**: `attitude_estimation/` uses scalar-last
`[qx, qy, qz, qw]`; `reaction_wheels/` uses scalar-first `[q0, q1, q2, q3]`. Not a
bug -- each subproject is internally consistent, but worth knowing before reading
across both.

## A few findings worth reading

The estimation layer's test suite surfaced several results that weren't obvious
going in (full derivations and numbers in
[`attitude_estimation/ATTITUDE_ESTIMATION_NOTES.md`](attitude_estimation/ATTITUDE_ESTIMATION_NOTES.md)):

- **A single-vector sensor's innovation has 2 real degrees of freedom, not 3.**
  `H = [v̂×]` has a null space exactly along `v̂`, which coincides with the
  measurement noise model's own null direction -- so a Monte Carlo consistency
  check across 200 trials found `E[NIS] = 2`, not the textbook `3`, for every
  clean single-vector-sensor filter in this project. Confirmed via a worked
  example and connected to the Kalman gain's exact-zero row on that axis.
- **The "statistically correct" fault-detection gate loses to the simple one.**
  Mahalanobis distance gating (which properly weights by `S⁻¹`) was tested
  against a plain Euclidean-norm gate on the same disturbance -- Mahalanobis had a
  *higher* false-rejection rate (272/2081 vs. 175/2081), because `S⁻¹` amplifies
  ordinary noise on the sensor's structurally uninformative axis. Neither
  re-deriving the correct degrees of freedom nor projecting out the null axis
  closed the gap.
- **A single sensor can't detect its own persistent miscalibration.** A fixed
  magnetometer misalignment up to 40x the sensor noise left steady-state NIS
  completely flat (~2.0, same as a perfectly calibrated sensor) -- the filter just
  absorbs a constant bias into its attitude estimate instead of flagging it, since
  there's no independent reference to disagree with. Adding a second, independent,
  unbiased sensor (sun sensor) makes the same bias show up as a cleanly growing
  NIS on *both* channels -- the general principle behind every fault-detection
  scheme here: redundancy, not cleverer math on one channel, is what makes
  persistent bias observable at all.

## References

- Crassidis, J. L., & Markley, F. L. *Fundamentals of Spacecraft Attitude
  Determination and Control*. Springer, 2014.
- Wie, B. *Space Vehicle Dynamics and Control*. AIAA, 2008.
- Andrews, S. F., Bilanow, S. "Recent Flight Results of the TRMM Kalman Filter."
  NASA Goddard -- the real-flight precedent for several of the failure modes and
  fixes modeled in `attitude_estimation/` (TAM alignment bug, MTB contamination,
  residual-tolerance FDC).
