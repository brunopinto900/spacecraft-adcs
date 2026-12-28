# Spacecraft ADCS: Attitude Estimation, Fault Detection, and Reaction-Wheel Actuation

## Abstract

A from-scratch spacecraft Attitude Determination and Control System is built
and tested as a closed loop: a Multiplicative Extended Kalman Filter (MEKF)
estimates 3-axis attitude from gyro and vector-sensor measurements, a PD
controller converts that estimate into a torque command, and a 4-wheel
reaction-wheel pyramid converts the torque command into motion. The system is
used to test, rather than assume, three standard claims: that a single-vector
sensor's innovation is chi-squared with 3 degrees of freedom, that Mahalanobis
gating dominates a simple Euclidean gate for fault detection, and that a
single sensor can detect its own persistent miscalibration. All three turn
out false under the conditions tested here. A separate, real engineering bug
-- a ~2000-4000x inertia mismatch between the estimation and actuation
subsystems -- is found and fixed as part of integrating the two.

## 1. Introduction

A spacecraft's attitude control cycle has three distinct problems: estimate
the current attitude from noisy sensors, decide the correction needed to
reach a commanded attitude, and actuate that correction through hardware with
finite torque and speed limits. This work implements all three as one
pipeline -- orbit propagation with mission-mode switching (sun-pointing /
nadir-pointing / comms-relay), MEKF-driven attitude estimation, and
reaction-wheel torque allocation -- and uses an isolated per-subsystem test
suite to find where each layer's standard assumptions hold and where they do
not.

Three results carry the paper:

1. A single-vector sensor's innovation has 2 real degrees of freedom, not the
   textbook 3, because its measurement matrix and its noise model share the
   same null direction.
2. Mahalanobis gating, which is the theoretically correct fault-detection
   statistic, has a *higher* false-rejection rate than a plain Euclidean gate
   on the same disturbance -- the "correct" generalization is not the better
   one here.
3. A single sensor cannot detect its own constant bias; a second, independent
   sensor can, because the problem only becomes overdetermined with two.

A fourth, non-statistical result is reported as an engineering case study: a
real ~2000-4000x inertia mismatch between the estimation subsystem's
spacecraft model and the actuation subsystem's wheel-sizing model, found and
fixed while integrating the two.

Full derivations and detailed per-test numeric results are in the appendices;
the main body states what was tested and what was found.

## 2. System Architecture

Each control cycle closes a single estimation-control-actuation loop:

1. **Estimation.** The MEKF propagates the attitude quaternion using
   gyro-measured rate and a random-walk bias state, then corrects the
   estimate against a vector-sensor measurement (nadir, sun, or star-tracker
   direction).
2. **Control.** A PD law forms the attitude and rate error against the
   active mission-mode reference and outputs a commanded body torque,
   `u_cmd`.
3. **Allocation.** `u_cmd` is distributed across four reaction wheels via the
   Moore-Penrose pseudoinverse of the pyramid geometry,
   `tau_rw = pinv(A^T) · u_cmd`, where `A` is the 4x3 matrix of wheel spin
   axes.
4. **Actuation.** Each wheel's torque is clipped by its own speed and torque
   limits, passed through a fixed per-wheel misalignment, and summed back
   into a body-frame torque that drives the rigid-body dynamics the MEKF
   estimates from -- closing the loop.

A single shared parameter file defines the spacecraft inertia and the
reaction-wheel momentum budget used by both the estimation/dynamics layer and
the actuation layer (Section 5, Appendix D).

## 3. Attitude Estimation

### 3.1 MEKF Overview

The filter tracks a quaternion for the full attitude and an MRP-scale error
state for the correction, propagated with gyro rate and a random-walk bias,
corrected against a vector measurement via the standard EKF gain, then reset
by folding the corrected small-angle error back into the quaternion. Full
equations: Appendix E.

### 3.2 Case Study: MTB Contamination and Fault Detection

**Scenario.** A magnetic-torquer-bar (MTB) desaturation firing couples
current into the magnetometer reading, corrupting the measurement for a
short, time-localized window -- modeled after a real TRMM flight failure mode
[3]. Four filters see the same disturbance: no fault detection, a dynamic
Euclidean-norm 3-sigma gate, a Mahalanobis-distance gate, and an NIS-driven
soft (inflation) gate.

**Result.** Both hard gates reject the disturbance cleanly (6/6 steps during
the pulse), but the Mahalanobis gate has a *higher* false-rejection rate
outside the pulse than the simpler Euclidean gate:

![Mahalanobis vs Euclidean FDC gate](../attitude_estimation/results/mahalanobis_vs_euclidean_rejection.png)

175/2081 (8.4%) false rejections for the Euclidean gate vs. 272/2081 (13.1%)
for Mahalanobis. Full per-window error and NIS tables, and the structural
reason Mahalanobis underperforms here: Appendix B.

### 3.3 Case Study: Persistent Bias and Sensor Redundancy

**Scenario.** A fixed magnetometer misalignment, up to 40x the sensor noise,
is held constant while a single-sensor filter runs to steady state. The same
scenario is then repeated with a second, independent, unbiased sensor (sun
sensor) added.

**Result.** With one sensor, steady-state NIS stays flat at ~2.0 regardless
of bias magnitude -- the filter absorbs the bias into the attitude estimate
instead of flagging it. With two sensors, steady-state NIS on the biased
channel climbs monotonically with the bias, and the *other*, unbiased
channel's NIS climbs too, because the two measurements can no longer both be
satisfied at once:

![Persistent bias redundancy](../attitude_estimation/results/persistent_bias_redundancy.png)

Full bias-vs-NIS table: Appendix C.

### 3.4 NIS Consistency: E[NIS] = 2, Not 3

**Scenario.** A 50-trial Monte Carlo sweep across four independent
single-vector-sensor failure-mode tests (calibration bias, ephemeris error,
MTB contamination, TMI disturbance), each pooling per-step NIS from its own
clean (undisturbed) filter.

**Result.** Every clean filter's mean NIS sits at ~2.0, consistent with a
chi-squared(2) bound, not the chi-squared(3) bound a 3-vector measurement
would suggest:

![NIS Monte Carlo consistency](../attitude_estimation/results/nis_monte_carlo_consistency.png)

Why a single-vector measurement carries only 2 real degrees of freedom:
Appendix A.

## 4. Reaction-Wheel Actuation

Four wheels in a pyramid configuration (`[1,1,1]`, `[1,-1,-1]`, `[-1,1,-1]`,
`[-1,-1,1]`, each normalized) receive torque via the pseudoinverse allocation
in Section 2. Each wheel's commanded torque is clipped to `±TAU_MAX`; once a
wheel's speed saturates, torque that would push it further in the same
direction is blocked, but torque that would decelerate it is still applied
-- a real bug in the original saturation logic (unconditional zeroing)
is documented and fixed in Appendix D.

**Case study: a real mass/inertia mismatch.** The estimation subsystem's
spacecraft model (`I_b = diag([10, 5, 7.5]) kg·m²`) and the actuation
subsystem's independently-developed wheel-sizing model (originally derived
for a 2.6 kg CubeSat, `I ≈ 0.00257 kg·m²` per axis) were never checked against
each other before integration -- a ~1900-3900x mismatch per axis. Integrating
the two without fixing this produced near-total loss of control (mean
attitude error 127°, wheels pinned at maximum speed for most of the run).
Both subsystems now share one inertia definition, and the wheels were
re-sized for the real body (target momentum capacity 0.4 N·m·s, max torque 25
mN·m, max speed 6000 rpm). Full case study: Appendix D.

## 5. Mission-Mode Integration Results

With the shared parameters in place, mission mode (orbit propagation, mode
switching, MEKF-driven control, reaction-wheel actuation) was run for one
full orbit (~5492 s), controlling off the live MEKF estimate.

**Estimation error** (true vs. estimated attitude):

| Statistic | Value |
|---|---|
| Mean | 0.178 deg |
| 95th percentile | 0.471 deg |
| Max | 1.244 deg |
| End of run | 0.341 deg |

**Control-tracking error** (commanded vs. current attitude; large transients
coincide with mode-switch commands, not estimator failure):

| Statistic | Value |
|---|---|
| Mean | 19.61 deg |
| 95th percentile | 110.22 deg |
| Max | 179.96 deg |
| End of run | 0.17 deg |

**Reaction-wheel behavior:**

| Statistic | Value |
|---|---|
| Max wheel speed | 480.1 rad/s (76% of 628.3 rad/s budget) |
| Mean wheel speed | 201.4 rad/s |
| Mean commanded torque norm | 3.10e-4 N·m |
| Max commanded torque norm | 6.50e-3 N·m |
| Mean actual torque norm | 3.09e-4 N·m |

No wheel saturates to lockup; the controller tracks each mode-switch
reference and settles to sub-degree error between transitions.

## 6. Conclusion

A from-scratch MEKF/reaction-wheel ADCS stack was used to test three
standard assumptions against real simulated data, and found each one false
under the tested conditions: single-vector NIS is chi-squared(2) not (3);
Mahalanobis gating underperforms a Euclidean gate on this sensor's structure;
and single-sensor NIS is structurally blind to persistent bias, while
two-sensor redundancy restores it. A real cross-subsystem inertia mismatch
was found and fixed while integrating estimation and actuation, re-grounding
reaction-wheel sizing to the actual spacecraft body. Planned next steps:
a Monte Carlo NEES/NIS consistency sweep across all existing failure-mode
tests, and merging a separate magnetic-torquer-bar desaturation project into
this stack.

## References

[1] J. L. Crassidis and F. L. Markley, *Fundamentals of Spacecraft Attitude
Determination and Control*. Springer, 2014.

[2] B. Wie, *Space Vehicle Dynamics and Control*. AIAA, 2008.

[3] S. F. Andrews and S. Bilanow, "Recent Flight Results of the TRMM Kalman
Filter," NASA Goddard Space Flight Center.

---

## Appendix A: NIS Degrees of Freedom for a Single-Vector Measurement

A unit-vector measurement `y = v_hat + n` (e.g., sun direction, nadir
direction) has measurement sensitivity matrix `H = [v_hat x]` (the skew
matrix of the reference direction) in the MEKF's attitude error state. `H`
has rank 2: its null space is exactly the span of `v_hat` itself, since
`[v_hat x] v_hat = v_hat x v_hat = 0`.

The tangential noise model used throughout this project is `n = eta x
v_hat`, `eta` small and isotropic -- by construction, `n` also has no
component along `v_hat`. The innovation `y - v_hat_pred` therefore has an
identically-zero component along `v_hat` regardless of the filter's actual
error, for any run, not just in expectation.

The innovation covariance `S = H P H^T + R` inherits this structure: it is
rank-deficient along `v_hat` (in the noise-free limit) or has a strongly
suppressed eigenvalue along it (with R's own null-space contribution). The
Kalman gain's row along `v_hat` is correspondingly near-zero -- the filter
cannot and does not use the uninformative component of the innovation.

NIS `d^2 = innovation^T S^-1 innovation`, built from a quantity that only
carries 2 real degrees of freedom, is therefore chi-squared(2) in
expectation (`E[NIS] = 2`), not chi-squared(3). A 50-trial Monte Carlo
check (Section 3.4) across four independent clean filters confirms this:
mean NIS 1.992-1.997 per test, all within the chi-squared(2) 95% confidence
bound for the pooled sample size, not within the chi-squared(3) bound.

This is a structural property of any single-vector attitude measurement, not
specific to this project's filter implementation.

## Appendix B: Mahalanobis vs. Euclidean Gate -- Full Analysis

**Setup.** `magnetometer_mtb_contamination_test.py` injects a fixed-direction,
fixed-magnitude contamination vector into the magnetometer reading for a 30 s
window. Five filters run identically otherwise: clean (no disturbance), MTB
with no gate, MTB with a dynamic Euclidean 3-sigma gate
(`|y - v_hat| > 3*sqrt(trace(S))`, S recomputed from the filter's current P
every step), MTB with a Mahalanobis gate (`d^2 > chi2.ppf(0.9973, df=3) =
14.16`), and MTB with an NIS-inflation soft gate.

**Error, outside the firing window** (ordinary noise floor, deg):

| | b1 | b2 | b3 |
|---|---|---|---|
| Clean | 0.5684 | 0.4597 | 1.1810 |
| MTB (disturbed) | 0.5913 | 0.4657 | 1.2237 |

**Error, during the firing window** (deg):

| | b1 | b2 | b3 |
|---|---|---|---|
| Clean | 0.2113 | -0.3372 | 0.6221 |
| MTB, no gate | -1.5940 | 0.8122 | 3.3032 |
| MTB, Euclidean gate | 0.1371 | -0.3700 | -0.2352 |
| MTB, Mahalanobis gate | 0.0799 | -0.1857 | -1.2961 |

**NIS, quiet baseline vs. during the pulse:**

| | Quiet | During pulse |
|---|---|---|
| Clean | 1.962 | 3.611 |
| MTB, no gate | 2.006 | 31.493 |
| MTB, Mahalanobis gate (pre-gate NIS) | 6.567 | 68.254 |

**False-rejection rate outside the pulse:** Euclidean 175/2081 (8.4%);
Mahalanobis 272/2081 (13.1%). Both gates reject 6/6 pulse steps.

**Why Mahalanobis loses.** `S^-1` weights each direction of the innovation by
its inverse variance. The direction where `S` is smallest is along `v_hat`
itself -- exactly the direction `H`'s null space removes the state-estimate
uncertainty's contribution to `S`, leaving only the sensor noise `R`. Mahalanobis
amplifies ordinary noise on precisely this structurally uninformative axis,
inflating `d^2` on clean steps and over-triggering the gate. This is
compounded by a feedback loop shared with the Euclidean gate: a false
rejection skips `correct()`, so `P` stays inflated, growing the next
residual (and threshold) together.

**Attempted fixes that did not close the gap.** Correcting the chi-squared
comparison to the true df=2 threshold (11.83 instead of 14.16) made false
rejections *worse* (291/2081) -- it only tightens the cutoff, without
touching the per-axis `1/S` weighting that causes the amplification.
Projecting the innovation onto the 2 directions `H` actually spans before
computing `d^2` (removing the null axis from the statistic entirely) helped
slightly (282/2081) but still underperformed Euclidean's 175/2081. The
weakness is structural -- inverse-variance weighting amplifies noise on any
axis where `S` is small, whether that axis is truly uninformative or just
transiently confident -- not a labeling error in the degrees of freedom.
Decision: keep the Euclidean gate for this sensor.

## Appendix C: Persistent Bias and Cross-Sensor Observability

**Setup.** A fixed magnetometer calibration bias (rotation about a fixed
axis) is held constant from `t=0`, magnitude swept from 0 deg to 20 deg (up
to 40x the sensor noise, `sigma_mag = 0.5 deg`). Single-sensor steady-state
NIS: flat at ~2.0 for every bias magnitude tested (2.000, 2.000, 2.000,
2.001, 2.002 across the sweep) -- only the first few steps spike (NIS 86, 33,
15, ... at a 20 deg bias) before decaying back to ~2 within ~20 steps, as the
filter converges to absorb the bias into the attitude estimate. A constant
rotation bias is indistinguishable from "the body really is rotated that
much" to a filter with only one vector reference.

**With a second, independent, unbiased sensor** (sun sensor,
`sigma_sun = 0.2 deg`) corrected sequentially each step, steady-state NIS
climbs monotonically with the bias on *both* channels:

| Bias (deg) | Mag NIS | Sun NIS | Combined |
|---|---|---|---|
| 0 (sanity) | 2.028 | 1.991 | 4.020 |
| 0.5 | 2.116 | 2.019 | 4.135 |
| 2.5 | 4.232 | 2.686 | 6.918 |
| 5.0 | 11.098 | 4.848 | 15.946 |
| 10.0 | 40.469 | 14.075 | 54.544 |
| 20.0 | 173.350 | 55.550 | 228.900 |

The unbiased sun sensor's own NIS rises because the filter's single attitude
state must now compromise between what the (biased) magnetometer implies and
what the (clean) sun sensor implies -- pulling the estimate toward the mag's
biased reading pulls it away from where the sun sensor says it should be, so
neither residual can be driven to zero simultaneously. This is the
overdetermined system becoming observable as non-vanishing steady-state
residual on both channels, not just the biased one.

**Not implemented here, proposed as the correct fix (what TRMM itself did):
cross-calibration via the rotation-invariant dot product.** For any proper
rotation, the angle between two measured vectors (`v_B1 . v_B2`) equals the
angle between their known inertial references (`v_N1 . v_N2`), independent of
attitude. A persistent disagreement between these two angles -- rather than
between either sensor and the filter's own estimate -- isolates a sensor
miscalibration from an attitude error directly, without needing a second
filter run. NIS-driven R-inflation would reduce the practical impact of the
bias but not diagnose it: it perpetually down-weights the bad sensor without
ever learning its actual offset.

## Appendix D: Reaction-Wheel Allocation, Saturation, and the Mass/Inertia Case Study

**Allocation.** Given a commanded body torque `u_cmd` from the attitude
controller, each wheel's commanded torque is

```
tau_rw_cmd = clip(pinv(A^T) @ u_cmd, -TAU_MAX, TAU_MAX)
```

where `A` is the 4x3 matrix of (normalized) wheel spin axes,
`[1,1,1]/sqrt(3)`, `[1,-1,-1]/sqrt(3)`, `[-1,1,-1]/sqrt(3)`,
`[-1,-1,1]/sqrt(3)`. `pinv(A^T)` is the Moore-Penrose pseudoinverse,
distributing `u_cmd` across the redundant (4-actuator, 3-DOF) pyramid in the
least-squares sense.

**Saturation (fixed logic).** For each wheel `i`, with current speed
`w_rw[i]` and commanded torque `tau_cmd[i]`:

```
if |w_rw[i]| < W_RW_MAX:          tau_actual[i] = tau_cmd[i]
elif sign(tau_cmd[i]) != sign(w_rw[i]):  tau_actual[i] = tau_cmd[i]   # decelerating
else:                              tau_actual[i] = 0                  # blocked
```

The original logic zeroed `tau_actual[i]` unconditionally once
`|w_rw[i]| >= W_RW_MAX`, including torque that would have decelerated the
wheel back down -- a permanent lockout once any wheel saturated. The middle
branch above is the fix: saturation only blocks torque that would push the
wheel further in the same direction.

Wheel speed updates as `w_rw[i] += (tau_actual[i] / J_RW) * dt`, clipped to
`±W_RW_MAX` for numerical safety. Actual body torque delivered is
`A_misaligned^T @ tau_actual`, where `A_misaligned` applies a fixed per-wheel
alignment error (10 deg random tilt per axis, seeded for reproducibility) --
the actuator never delivers torque through the nominal axes exactly.

**Mass/inertia mismatch case study.** The estimation subsystem's spacecraft
model, `I_b = diag([10.0, 5.0, 7.5]) kg·m²`, and the actuation subsystem's
independently-developed wheel-sizing model (derived for a 2.6 kg CubeSat,
`I ≈ 0.00257 kg·m²` per axis) were developed and tested in isolation, each
passing its own tests, with no check that the two referred to the same
physical body. Per-axis ratios: `10/0.00257 ≈ 3891`, `5/0.00257 ≈ 1946`,
`7.5/0.00257 ≈ 2918` -- a ~1900-3900x mismatch.

Wiring the actuation subsystem's existing (CubeSat-sized) wheels into the
estimation subsystem's (much larger) plant produced near-total loss of
control: mean attitude error 127°, wheels pinned at maximum speed for nearly
the entire run, actual delivered torque near zero.

**Fix.** A single shared parameter file now defines `I_b` once, used by both
subsystems. Reaction-wheel sizing was re-grounded for the real body:
`TAU_MAX = 0.025 N·m`, `RPM_MAX = 6000` (`W_RW_MAX = 628.3 rad/s`),
`H_RW_MAX = 0.4 N·m·s` target momentum capacity, `J_RW = H_RW_MAX / W_RW_MAX
= 6.37e-4 kg·m²`. Sanity check: a 90 deg slew in ~60 s at `I ~ 10 kg·m²`
demands ~0.26 N·m·s of momentum, comfortably under the 0.4 N·m·s budget.
Controller timing was retuned accordingly (`T_SETTLE`: 6 s -> 30 s,
`ZETA`: 0.707 -> 0.9) -- the old settling time demanded far more torque than
a reasonably-sized wheel can deliver at this inertia. Re-integrated, mission
mode returns to the Section 5 results: no lockup, wheels at ≤76% of budget.

## Appendix E: MEKF Formulation

State: attitude quaternion `q` (propagated directly, not as an error state)
plus a 6-element error state `x = [dtheta(3), db(3)]` -- small-angle attitude
error and gyro bias error, both reset to zero after every correction.

**Propagate** (gyro rate `w_meas`, current bias estimate `b`):

```
w_hat = w_meas - b
q <- Xi(w_hat, dt) @ q                      (quaternion kinematics, renormalized)

Phi = [[Phi_rot(w_hat, dt),  -dt*I],
       [0,                    I   ]]

Q = [[(sigma_v^2*dt + sigma_u^2*dt^3/3)*I,  -(sigma_u^2*dt^2/2)*I],
     [-(sigma_u^2*dt^2/2)*I,                 sigma_u^2*dt*I       ]]

P <- Phi @ P @ Phi^T + Q
```

`sigma_v`: gyro angle random walk. `sigma_u`: gyro bias rate random walk.
`Phi12 = -dt*I` is the small-angle (`w*dt` tiny, ~1e-4 rad/step here)
approximation of the exact rotation-bias coupling integral; `Q` is the
standard closed-form discretization for a 2-state (angle, rate-bias)
random-walk pair [1, Ch. 7].

**Correct** (vector measurement `y`, known inertial reference `v_N`):

```
v_hat = A(q) @ v_N
H = [skew(v_hat), 0]                        (bias doesn't affect a vector measurement directly)
S = H @ P @ H^T + R,   R = sigma^2 * I
K = P @ H^T @ S^-1
dx = K @ (y - v_hat)
dtheta, db = dx[:3], dx[3:]

q <- delta_q(dtheta) (x) q,  renormalized   (reset: fold small-angle error into q)
b <- b + db
P <- (I - K@H) @ P @ (I - K@H)^T + K @ R @ K^T    (Joseph form, numerically stable)
```

A star-tracker (full-attitude) measurement uses `H = [I3, 0]` directly instead
of a skew matrix, since it observes the complete attitude rather than a
single direction.
