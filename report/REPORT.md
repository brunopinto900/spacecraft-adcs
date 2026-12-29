# Spacecraft ADCS: Attitude Estimation, Fault Detection, and Reaction-Wheel Actuation

## Abstract

A from-scratch spacecraft Attitude Determination and Control System is built
and tested as a closed loop: a Multiplicative Extended Kalman Filter (MEKF)
estimates 3-axis attitude from gyro and vector-sensor measurements, a PD
controller converts that estimate into a torque command, and a 4-wheel
reaction-wheel pyramid converts the torque command into motion. The system is
used to test, rather than assume, three claims about this kind of filter:
that a single *unit-vector* sensor's innovation is chi-squared with 3
degrees of freedom, that Mahalanobis gating dominates a simple Euclidean
gate for fault detection, and that a single sensor can detect its own
persistent miscalibration. All three fail under the conditions tested here
-- each is a known structural or observability-theory result, not a new
discovery; what this work adds is a concrete, code-level demonstration of
each in a working MEKF, with the magnitude and mechanism measured rather
than assumed.
Two further consistency checks are carried through with the same rigor and
reported alongside: whether the filter's own claimed uncertainty is
trustworthy while it is recovering from a bad initial attitude, and whether
a consistent NIS also implies a white innovation. Both confirm, rather than
contradict, established filter-consistency practice, included here as
depth, not as new claims.

## 1. Introduction

A spacecraft's attitude control cycle has three distinct problems: estimate
the current attitude from noisy sensors, decide the correction needed to
reach a commanded attitude, and actuate that correction through hardware with
finite torque and speed limits. This work implements all three as one
pipeline: orbit propagation with mission-mode switching (sun-pointing /
nadir-pointing / comms-relay), MEKF-driven attitude estimation, and
reaction-wheel torque allocation. It uses an isolated per-subsystem test
suite to find where each layer's standard assumptions hold and where they do
not.

This work makes three primary contributions:

1. A single-vector sensor's innovation has 2 real degrees of freedom, not the
   textbook 3, because its measurement matrix and its noise model share the
   same null direction.
2. Mahalanobis gating, the theoretically correct fault-detection statistic,
   buys nothing over a plain Euclidean gate on the same disturbance once the
   filter's initial covariance honestly matches its initial attitude error:
   both gates reject identically, with zero false rejections. An
   under-confident initial covariance, not gate choice, is what causes
   false rejections, by locking the filter out of its own first correction.
3. A single sensor cannot detect its own constant bias; a second, independent
   sensor can, because the problem only becomes overdetermined with two.

Two further results are included for depth rather than novelty, since both
confirm established filter-consistency theory rather than contradict it:
a badly-wrong initial attitude is always eventually recovered, but the
filter's own claimed uncertainty is badly wrong along the way unless the
initial covariance matches the true initial error (recovering and being
consistent while recovering are different properties); and a consistent NIS
does not imply a white innovation: a fast unmodeled disturbance's
autocorrelation survives the correction loop essentially unchanged.

Full derivations and detailed per-test numeric results are in the appendices;
the main body states what was tested and what was found.

![Mission-mode snapshot](../attitude_estimation/results/mission_mode_frame.png)

*Mission-mode 3D animation, captured during the NADIR-mode slew that follows
the first mode switch (Section 5): Earth/nadir and star-tracker sensor
vectors (dashed), body axes b1/b2/b3, and the comms-relay satellite in GEO.
Solid and faded/dashed body axes coincide closely even during this large
control-tracking transient, consistent with the sub-degree estimation error
reported in Section 5.*

## 2. System Architecture

Each control cycle closes a single estimation-control-actuation loop:

1. **Estimation.** The MEKF propagates the attitude quaternion using
   gyro-measured rate and a random-walk bias state, then corrects the
   estimate against a vector-sensor measurement (nadir, sun, or star-tracker
   direction).
2. **Control.** A PD law, `u_cmd = -K*beta_BR - P*w_BR`, forms the attitude
   error `beta_BR` (the MRP of the body attitude relative to the active
   mission-mode reference, not a generic small-angle error) and rate error
   `w_BR`, and outputs a commanded body torque, `u_cmd`. The gain relation
   `K = P^2/I_b[1,1]` (Appendix H) gives critical damping specifically for
   this MRP-error linearization; it is not the general small-angle
   critical-damping condition and would not hold unchanged under a
   different attitude-error parameterization.
3. **Allocation.** `u_cmd` is distributed across four reaction wheels via the
   Moore-Penrose pseudoinverse of the pyramid geometry,
   `tau_rw = pinv(A^T) · u_cmd`, where `A` is the 4x3 matrix of wheel spin
   axes.
4. **Actuation.** Each wheel's torque is clipped by its own speed and torque
   limits, passed through a fixed per-wheel misalignment, and summed back
   into a body-frame torque that drives the rigid-body dynamics the MEKF
   estimates from, closing the loop.

A single shared parameter file defines the spacecraft inertia and the
reaction-wheel momentum budget used by both the estimation/dynamics layer and
the actuation layer (Section 5, Appendix D).

**Verification approach.** Each subsystem is checked in isolation before
being wired into the Section 5 integration run: the MEKF's Jacobians are
checked against finite differences, closed-form rotation cases are checked
against exact quaternion kinematics (Appendix E), and the filter's
reported uncertainty is checked for consistency (NEES/NIS) rather than
just its point estimate. Failure-mode scenarios (Appendices B, C, G) are
modeled after a documented flight anomaly (TRMM's Kalman filter [3]) rather
than invented.

**Scope.** The magnetic field model is a tilted-dipole approximation, not
the full IGRF; the orbit is circular two-body Keplerian, without J2 or
drag; reaction-wheel desaturation (momentum management) is not
implemented. None of these affect the findings in Sections 3-5, which are
properties of the estimator and fault-detection logic, not of the
environment model.

### 2.1 Orbital Reference Frames

Nadir-pointing mode is defined relative to the Hill (LVLH) frame, not
directly in inertial coordinates. Given the spacecraft's inertial position
`r` and velocity `v`, the Hill frame's axes are

```
i_r     = r / |r|              (radial, Earth center to spacecraft)
i_h     = (r x v) / |r x v|    (orbit normal)
i_theta = i_h x i_r             (completes the right-handed triad)
```

![Hill frame](../attitude_estimation/results/hill_frame.png)

*Hill frame versors at a point on the orbit, plus the nadir direction
(`-i_r`) used to build the nadir-pointing reference frame.*

The DCM from the Hill frame to inertial, `[HN]`, has `i_r, i_theta, i_h` as
its columns (`v_N = [HN] v_H`). The nadir-pointing body frame used for mode
switching reorients these axes to the spacecraft body convention: body
x-axis = `-i_r` (points to nadir), y = `i_theta`, z = `-i_h`.

## 3. Attitude Estimation

### 3.1 MEKF Overview

The filter tracks a quaternion for the full attitude and a small-angle
(rotation-vector) error state `dtheta` for the correction -- not a modified
Rodrigues parameter, despite the similarity in spirit -- propagated with
gyro rate and a random-walk bias, corrected against a vector measurement
via the standard EKF gain, then reset by folding the corrected error back
into the quaternion via the exact axis-angle map `delta_q(dtheta) =
[axis*sin(|dtheta|/2), cos(|dtheta|/2)]`. Full
equations: Appendix E.

Each vector sensor's measurement is generated as `y = A(q_true) v_N + n`,
renormalized to a unit vector, where `v_N` is the sensor's known inertial
reference (Sun direction, Earth/nadir direction, or magnetic field
direction) and `n` is isotropic Gaussian noise sized to the sensor's
accuracy (Appendix H). Renormalizing leaves only the tangential component
of `n` (Appendix A), so the sensor's accuracy spec is directly the per-axis
noise standard deviation used in both simulation and the filter's `R`.

### 3.2 Case Study: MTB Contamination and Fault Detection

**Scenario.** A magnetic-torquer-bar (MTB) desaturation firing couples
current into the magnetometer reading, corrupting the measurement for a
short, time-localized window, modeled after a TRMM flight failure mode
[3]. Four filters see the same disturbance: no fault detection, a dynamic
Euclidean-norm 3-sigma gate, a Mahalanobis-distance gate, and an NIS-driven
soft (inflation) gate.

**Result.** Both hard gates reject the disturbance cleanly (6/6 steps during
the pulse), with zero false rejections outside it (0/2081, both gates),
*provided* the filter's initial covariance is set to its true initial
attitude error. An under-confident initial covariance relative to the true
error causes either gate to reject its own first correction and lock out
every correction after it, independent of which gate is used:

![Mahalanobis vs Euclidean FDC gate](../attitude_estimation/results/mahalanobis_vs_euclidean_rejection.png)

Matched initial covariance: 0/2081 false rejections, both gates. Under an
under-confident initial covariance (0.5 deg against a true 10 deg error):
175/2081 (8.4%) for Euclidean vs. 272/2081 (13.1%) for Mahalanobis, the same
single lockout episode for both, with Mahalanobis's inverse-variance
weighting extending it slightly longer. Full per-window error and NIS
tables, and the mechanism: Appendix B.

### 3.3 Case Study: Persistent Bias and Sensor Redundancy

**Scenario.** A fixed magnetometer misalignment, modeled after TRMM's
uncorrected TAM-to-body alignment bug [3], up to 40x the sensor noise, is
held constant while a single-sensor filter runs to steady state. The same
scenario is then repeated with a second, independent, unbiased sensor (sun
sensor) added.

**Result.** With one sensor, steady-state NIS stays flat at ~2.0 regardless
of bias magnitude: the filter absorbs the bias into the attitude estimate
instead of flagging it. With two sensors, steady-state NIS on the biased
channel climbs monotonically with the bias, and the *other*, unbiased
channel's NIS climbs too, because the two measurements can no longer both be
satisfied at once:

![Persistent bias redundancy](../attitude_estimation/results/persistent_bias_redundancy.png)

Full bias-vs-NIS table: Appendix C.

### 3.4 Case Study: Earth-Sensor Dropout

**Scenario.** The Earth/horizon sensor is blinded for a 1500 s window (the
TRMM sun-interference failure mode [3]); corrections are skipped, but
`predict()` keeps running on gyro alone. Two spacecraft are compared: static
(no axis is special) and commanded nadir-pointing, where b1's attitude error
is only ever corrected indirectly, riding on the correlations the b2/b3
corrections seed in `P`.

**Result.** The static spacecraft's error grows comparably on all three axes
during the dropout and converges evenly after reacquisition. The
nadir-pointing spacecraft's b1 axis spikes far higher during the dropout and
recovers much more slowly, because the dropout removes the only mechanism
available to correct it:

![Earth-sensor dropout](../attitude_estimation/results/mekf_earth_sensor_dropout.png)

| Time | Static b1/b2/b3 [deg] | Nadir b1/b2/b3 [deg] |
|---|---|---|
| Dropout ends (t=2500s) | -1.14 / -4.38 / 0.32 | 6.11 / -0.17 / -0.09 |
| +500 s | 0.74 / -2.86 / -0.28 | 2.90 / 0.01 / -0.03 |
| End of run (t=5490s) | -0.03 / 0.94 / -0.04 | 0.49 / 0.09 / -0.04 |

Full scenario setup: Appendix G.

### 3.5 NIS Consistency: E[NIS] = 2, Not 3

**Scenario.** A 50-trial Monte Carlo sweep across four independent
single-vector-sensor failure-mode tests (calibration bias, ephemeris error,
MTB contamination, TMI disturbance), each pooling per-step NIS from its own
clean (undisturbed) filter, plus a control case with a direct
(non-unit-vector) 3D measurement that has no structural null space.

**Result.** Every clean unit-vector filter's mean NIS sits at ~2.0,
consistent with a chi-squared(2) bound, not the chi-squared(3) bound a
3-vector measurement would suggest -- specifically because a *unit-vector*
measurement's innovation has only 2 real degrees of freedom, not because
chi-squared(3) is wrong in general: the control case's mean NIS is 3.013,
consistent with chi-squared(3), confirming the textbook bound holds
whenever the measurement is not constrained to a unit vector:

![NIS Monte Carlo consistency](../attitude_estimation/results/nis_monte_carlo_consistency.png)

Why a unit-vector measurement specifically carries only 2 real degrees of
freedom: Appendix A. Beyond this second-moment check, the innovation
sequence should also be serially uncorrelated; Appendix A also tests this
against a fast (31 rpm) unmodeled magnetic disturbance and finds the
correlation is not removed by the correction loop.

### 3.6 Consistency Under Model Error

**Scenario.** Two checks on whether the filter's own uncertainty matches
reality: (a) does the covariance ellipsoid's worst-case axis track the
structural null space of Appendix A as the spacecraft maneuvers under a
single-vector (Sun-only) correction, and (b) does the filter recover from a
badly-wrong initial attitude, and is its reported uncertainty consistent
with the true error while it does so.

**Result.** (a) With Sun-only correction, the worst-axis standard deviation
(~0.5-0.6 deg) rotates to track whichever body axis is instantaneously the
Sun line, the same null space derived in Appendix A, now visible directly
in the propagated covariance. With three sensors it stays uniformly small
(<0.1 deg) on all axes. (b) A wrong initial attitude is eventually recovered
regardless of the initial covariance `P0`, but a `P0` that understates the
true initial error leaves the filter badly overconfident during the
transient: NEES reaches ~6100 (vs. an expected ~3) for a 40 deg initial
error assumed to be 0.5 deg, even though the true error still converges to
0.11 deg by 27 s. Full tables: Appendix F.

## 4. Reaction-Wheel Actuation

Four wheels in a pyramid configuration (`[1,1,1]`, `[1,-1,-1]`, `[-1,1,-1]`,
`[-1,-1,1]`, each normalized) receive torque via the pseudoinverse allocation
in Section 2. Each wheel's commanded torque is clipped to `±TAU_MAX`; once a
wheel's speed saturates, torque that would push it further in the same
direction is blocked, but torque that would decelerate it is still applied
-- a real bug in the original saturation logic (unconditional zeroing)
is documented and fixed in Appendix D.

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

![Mode-switch timeline](../attitude_estimation/results/mode_switch_timeline.png)

*Mission-mode schedule over the run, with the real control-tracking-error
peak marked at each mode switch.*

## 6. Conclusion

A from-scratch MEKF/reaction-wheel ADCS stack tests three standard
assumptions against simulated data; each fails under the tested
conditions, and each is a known structural or observability-theory result
rather than a new discovery, demonstrated here concretely rather than
assumed: unit-vector-sensor NIS is chi-squared(2) not (3), because a unit
vector carries only 2 real degrees of freedom (a direct, non-unit-vector
measurement is confirmed chi-squared(3)-consistent by contrast); Mahalanobis
gating buys nothing over a Euclidean gate once initial covariance honestly
matches initial error (an under-confident one locks either gate out of
every correction, independent of gate choice); and single-sensor NIS is
structurally blind to persistent bias, an expected consequence of the bias
and the attitude error being unobservable from one vector alone, while
two-sensor redundancy restores it. Two further consistency checks confirm, rather than overturn,
established filter theory: a badly-wrong initial attitude always
re-converges, but the filter's claimed uncertainty is badly wrong along the
way unless the initial covariance matches the true error; and a consistent
NIS does not imply a white innovation: a fast unmodeled disturbance's
correlation survives the correction loop largely unchanged. Planned next
steps: a Monte Carlo NEES/NIS consistency sweep across all existing
failure-mode tests, and merging a separate magnetic-torquer-bar desaturation
project into this stack.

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

![Single-vector null-space geometry](../attitude_estimation/results/null_space_geometry.png)

*A single-vector measurement's innovation space: 2 observable (tangential)
directions, 1 structurally null direction along v_hat itself.*

The tangential noise model used to *generate* the simulated measurement is
`n = eta x v_hat`, `eta` small and isotropic; by construction, `n` also has
no component along `v_hat`. The innovation `y - v_hat_pred` therefore has an
identically-zero component along `v_hat` regardless of the filter's actual
error, for any run, not just in expectation. The exact covariance of this
tangential noise model is rank-2: `R_tangent = sigma^2 (I - v_hat v_hat^T)`,
a projector onto the tangent plane scaled by the sensor's noise variance.

The filter itself, however, uses the simpler isotropic `R = sigma^2 I`
(full rank 3), not `R_tangent` -- this is an approximation, not a bug: since
`H`'s null space already zeroes `P`'s contribution along `v_hat` regardless
of `R`, and the true innovation has no signal there either, the extra
(unused) variance `R` assigns to that axis never enters the state update.
It does, however, keep `S` full-rank (`S = H P H^T + R` is never literally
singular here; `v_hat^T S v_hat = sigma^2` exactly, not 0) and keeps `S^-1`
finite everywhere, which is what makes the Mahalanobis statistic computable
at all without a pseudo-inverse, and is why measured NIS sits near 2 rather
than exactly 2.000 (Appendix B discusses the consequence for the
Mahalanobis gate's sensitivity on this axis). The resulting anisotropy is
one of degree (how much larger the tangential eigenvalues of `S` are than
the radial one), not of a literal null space in `R` itself.

NIS `d^2 = innovation^T S^-1 innovation`, built from an innovation that only
carries 2 real degrees of freedom, is therefore chi-squared(2) in
expectation (`E[NIS] = 2`), not chi-squared(3). A 50-trial Monte Carlo
check (Section 3.5) across four independent clean filters confirms this:
mean NIS 1.992-1.997 per test, all within the chi-squared(2) 95% confidence
bound for the pooled sample size, not within the chi-squared(3) bound.

This is a structural property of a *unit-vector* attitude measurement
specifically -- the null space comes from `H = [v_hat x]` and from
discarding the sensor's raw magnitude at renormalization, not from "a
magnetometer" or "a vector sensor" in general. A direct (non-unit-vector)
3D measurement with isotropic noise and no structural null space is
chi-squared(3)-consistent, as confirmed by a control case with `H = I`:
mean NIS = 3.013, within the chi-squared(3) 95% bound [2.970, 3.030].

**Innovation whiteness.** NIS checks the innovation's *magnitude*; a
consistent filter's innovation should also be serially uncorrelated. The
onboard instrument disturbance used in `magnetometer_tmi_disturbance_test.py`
(a 31 rpm conically-scanning instrument, one of the four tests pooled in
Section 3.5's NIS Monte Carlo) spins much faster than the 5 s correction
period, so each correction samples
a near-random phase of it. In isolation, the raw disturbance's b2-component
autocorrelation is `rho(lag=5s) = -0.82`, strongly non-white. Run through the
actual filter, the post-switch innovation's autocorrelation at lags 1-5 (5-25
s) is `[-0.59, 0.35, 0.01, -0.35, 0.60]`: the correction loop does not launder
the correlation away, it survives into the real residual as an oscillating
pattern consistent with the fast spin aliasing against the slow sample rate.

## Appendix B: Mahalanobis vs. Euclidean Gate, Full Analysis

**Setup.** `magnetometer_mtb_contamination_test.py` injects a fixed-direction,
fixed-magnitude contamination vector into the magnetometer reading for a 30 s
window. Five filters run identically otherwise: clean (no disturbance), MTB
with no gate, MTB with a dynamic Euclidean 3-sigma gate
(`|y - v_hat| > 3*sqrt(trace(S))`, S recomputed from the filter's current P
every step), MTB with a Mahalanobis gate (`d^2 > chi2.ppf(0.9973, df=3) =
14.16`), and MTB with an NIS-inflation soft gate. Initial covariance (`sigma0`)
is set to match the true 10 deg initial attitude error.

**Error, outside the firing window** (ordinary noise floor, deg):

| | b1 | b2 | b3 |
|---|---|---|---|
| Clean | 0.7941 | 0.5730 | 1.5561 |
| MTB (disturbed) | 0.8048 | 0.5730 | 1.5826 |

**Error, during the firing window** (deg):

| | b1 | b2 | b3 |
|---|---|---|---|
| Clean | 0.2644 | -0.4895 | 1.4278 |
| MTB, no gate | -1.5278 | 0.6718 | 4.1241 |
| MTB, Euclidean gate | 0.2173 | -0.6287 | 1.2544 |
| MTB, Mahalanobis gate | 0.2173 | -0.6287 | 1.2544 |

**NIS, quiet baseline vs. during the pulse:**

| | Quiet | During pulse |
|---|---|---|
| Clean | 1.959 | 3.588 |
| MTB, no gate | 2.004 | 31.173 |
| MTB, Mahalanobis gate (pre-gate NIS) | 1.959 | 65.922 |

**False-rejection rate outside the pulse, by gate variant** (matched initial
covariance throughout; nominal rate is ~0.27% of 2081 = ~5.6 steps):

| Gate | Rejected during pulse | False outside pulse |
|---|---|---|
| No gate (always corrects) | n/a | n/a |
| Euclidean, `3*sqrt(tr(S))` | 6/6 | 0/2081 |
| Mahalanobis, `chi2(df=3)` threshold (14.16) | 6/6 | 0/2081 |
| Mahalanobis, `chi2(df=2)` threshold (11.83, the true df for this sensor) | 6/6 | 2/2081 |
| Mahalanobis, innovation projected onto `H`'s 2D row space before `d^2` | 6/6 | 7/2081 |
| R-inflation (soft gate, 2-sigma trigger) | 6/6 inflated | 6/2081 inflated |

All variants reject the pulse cleanly and sit at or near the nominal ~5.6
false-alarm count outside it; the spread among them (0, 2, 7) is ordinary
run-to-run variation at this sample size, not a structural ranking. Tightening
the Mahalanobis threshold to the correct df=2 value, or projecting the
innovation onto the 2 directions `H` actually spans, makes no practical
difference once initial covariance is correct. With a correctly-sized initial
covariance, gate choice is not what determines false-rejection rate here.

![Mahalanobis vs Euclidean gate comparison](../attitude_estimation/results/mahalanobis_vs_euclidean_rejection.png)

**Initialization sensitivity.** Re-running with an under-confident initial
covariance (`sigma0 = 0.5` deg against the true 10 deg error) reproduces a
large false-rejection rate for *both* gates: 175/2081 (8.4%) Euclidean,
272/2081 (13.1%) Mahalanobis. This is not steady-state gate behavior: it is
one contiguous lockout episode starting at `t=0` (284 consecutive rejections),
not a scatter of independent false alarms. An initial covariance too small
for the true initial error makes the filter's first correction look
anomalous, so it gets gated out; with no correction applied, the error grows
instead of shrinking, which gates out the next one too, and so on for
~1400 s before the drifting estimate and the (unupdated, still-tight)
covariance happen to realign enough for a correction to pass. The lockout,
not the choice of gate, produces the inflated rate; both gates trigger it.

The two gates do differ once locked out: Mahalanobis stays locked out longer
(272 vs. 175 steps) because `S^-1` weights the innovation by its inverse
variance, and the direction where `S` is smallest is along `v_hat` itself
(`H`'s null space zeroes the state-estimate uncertainty's contribution to
`S` there, leaving only the sensor noise `R`: `v_hat^T H P H^T v_hat = 0`
for any `P`, so this axis is weakly thinner than the tangential ones
regardless of `P`'s size). The *size* of that gap scales with how much
larger the tangential variance `H P H^T` is than `R`: here, measured
directly from the filter's own `S` over the quiet window, the tangential
eigenvalues are only ~1.29-1.30x the radial one (~1.14x in standard
deviation) -- a mild anisotropy, not a dramatic one, because this sensor's
steady-state attitude uncertainty is only comparable to, not much larger
than, its own measurement noise. During the recovery tail, that mild
weighting makes Mahalanobis marginally more sensitive to ordinary residual
noise on this axis than the unweighted Euclidean norm, extending (not
causing) the shared lockout.

![Mahalanobis vs Euclidean gate geometry](../attitude_estimation/results/mahalanobis_geometry.png)

*Schematic, not to scale: drawn exaggerated for visual clarity. The actual
measured ratio in this test is only ~1.14 in standard deviation (~1.3 in
variance), not the dramatic thin-ellipse-vs-circle difference drawn here.
`S` is anisotropic (thin along v_hat, wide tangentially) in sign always, but
its magnitude depends on how large the filter's tangential uncertainty is
relative to sensor noise.*

**Lockout, isolated** (`init_lockout_test.py`, no MTB disturbance, isolating
the mechanism above from the MTB case study): the same mismatched
`sigma0 = 0.5 deg` against a true 10 deg error produces one contiguous
lockout episode from `t=0`:

| Gate | Episode length | Peak error during lockout |
|---|---|---|
| Euclidean | 284 steps (1420 s) | 13.60 deg |
| Mahalanobis | 381 steps (1905 s) | 13.60 deg |

With a matched `sigma0`, both gates give 0 steps locked out, confirming the
mechanism is the mismatch, not the gate.

**Two fixes, tested against the same mismatched initialization:**

| Fix | Result |
|---|---|
| Gate off for the first `T_acq` seconds, always correct | Any `T_acq >= 100 s` fully prevents the lockout (0 steps, peak error 9.99 deg, i.e. no growth past the initial error) |
| Force a correction after `K` consecutive rejections | Lockout bounded tightly by `K` itself (`K=1` to to `K=10` steps gives exactly 1 to 10-step lockouts), peak error stays within ~0.3 deg of the initial 10 deg |

Both close the gap. Forced-update-after-`K` is the more robust fix: it
needs no a-priori estimate of acquisition duration and bounds the
worst-case lockout length by construction, whereas gate-off-during-
acquisition requires guessing `T_acq` long enough for the specific initial
error (a value tuned here, not derived).

**Decision.** Keep the Euclidean gate for this sensor: it costs less to
compute, needs no matrix inverse, and performs identically to Mahalanobis
once initialization is correct. The lesson that matters operationally is not
gate choice; it is sizing the initial covariance honestly, and, failing
that, bounding the worst case with a forced-update rule rather than letting
a gate reject indefinitely.

## Appendix C: Persistent Bias and Cross-Sensor Observability

A single sensor's blindness to its own persistent bias is a known
observability result, not a new finding: a constant bias and a constant
attitude offset act identically on a single vector measurement, so no
estimator, however implemented, can distinguish them from one channel
alone. What is measured here is the concrete consequence for NIS
specifically (it stays flat and consistent-looking even as the bias grows
to 40x the sensor noise) and the quantitative behavior once a second sensor
is added.

**Setup.** A fixed magnetometer calibration bias (rotation about a fixed
axis) is held constant from `t=0`, magnitude swept from 0 deg to 20 deg (up
to 40x the sensor noise, `sigma_mag = 0.5 deg`). Single-sensor steady-state
NIS: flat at ~2.0 for every bias magnitude tested (2.000, 2.000, 2.000,
2.001, 2.002 across the sweep); only the first few steps spike (NIS 86, 33,
15, ... at a 20 deg bias) before decaying back to ~2 within ~20 steps, as the
filter converges to absorb the bias into the attitude estimate. A constant
rotation bias is indistinguishable, to a filter with only one vector
reference, from a genuine attitude offset of the same magnitude.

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
what the (clean) sun sensor implies: pulling the estimate toward the
magnetometer's biased reading moves it away from the attitude the sun sensor
indicates, so neither residual can be driven to zero simultaneously. This is
the overdetermined system becoming observable as non-vanishing steady-state
residual on both channels, not just the biased one.

**Not implemented here, proposed as a correct fix: cross-calibration via the
rotation-invariant dot product.** (This is a standard attitude-independent
calibration technique, not a claim about what TRMM itself implemented --
unlike the MTB, TAM-alignment, and ephemeris-threshold claims elsewhere in
this report, no page reference backs an attribution to [3] here, so none is
made.) For any proper
rotation, the angle between two measured vectors (`v_B1 . v_B2`) equals the
angle between their known inertial references (`v_N1 . v_N2`), independent of
attitude. A persistent disagreement between these two angles (rather than
between either sensor and the filter's own estimate) isolates a sensor
miscalibration from an attitude error directly, without needing a second
filter run. NIS-driven R-inflation would reduce the practical impact of the
bias but not diagnose it: it perpetually down-weights the bad sensor without
ever learning its actual offset.

## Appendix D: Reaction-Wheel Allocation and Saturation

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
wheel back down: a permanent lockout once any wheel saturated. The middle
branch above is the fix: saturation only blocks torque that would push the
wheel further in the same direction.

Wheel speed updates as `w_rw[i] += (tau_actual[i] / J_RW) * dt`, clipped to
`±W_RW_MAX` for numerical safety. Actual body torque delivered is
`A_misaligned^T @ tau_actual`, where `A_misaligned` applies a fixed per-wheel
alignment error (10 deg random tilt per axis, seeded for reproducibility) --
the actuator never delivers torque through the nominal axes exactly.

## Appendix E: MEKF Formulation

State: attitude quaternion `q` (propagated directly, not as an error state)
plus a 6-element error state `x = [dtheta(3), db(3)]`: small-angle attitude
error and gyro bias error, both reset to zero after every correction.

![MEKF signal flow](../attitude_estimation/results/mekf_signal_flow.png)

*MEKF propagate-update-reset cycle, one step per gyro sample.*

**Propagate** (gyro rate `w_meas`, current bias estimate `b`). `Theta(w_hat,
dt)` denotes the discrete quaternion propagation matrix (a function of rate
and time step, `transition()` in code) -- distinct from `Xi(q)` (a function
of the quaternion alone, `xi()` in code, used only in the additive-EKF
covariance transform elsewhere in this codebase): the two are not
interchangeable, and the symbols are kept separate here to avoid the clash:

```
w_hat = w_meas - b
q <- Theta(w_hat, dt) @ q                   (quaternion kinematics, renormalized)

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

**Correct** (vector measurement `y`, known inertial reference `v_N`). `A(q)`
is the direction cosine matrix (rotation matrix) corresponding to quaternion
`q`, mapping an inertial-frame vector to its body-frame representation:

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

## Appendix F: Filter Consistency, Covariance-Axis Alignment and Recovery from a Bad Initial Attitude

**Covariance-axis alignment.** With a single Sun-line correction, three 9 s
segments slew the spacecraft about b1, b2, then b3 in turn. The worst-axis
standard deviation tracks whichever body axis is instantaneously the Sun
line, exactly the null-space direction of Appendix A, now visible directly
in the propagated covariance:

| Segment | Sun only: b1/b2/b3 std [deg] | Sun+mag+star: b1/b2/b3 std [deg] |
|---|---|---|
| 1 (t=9s) | 0.529 / 0.100 / 0.100 | 0.041 / 0.040 / 0.099 |
| 2 (t=18s) | 0.100 / 0.100 / 0.556 | 0.099 / 0.040 / 0.041 |
| 3 (t=27s) | 0.100 / 0.100 / 0.582 | 0.040 / 0.099 / 0.041 |

![Covariance-axis alignment](../attitude_estimation/results/covariance_axes.png)

**Recovery from a bad initial attitude.** `q0` is set wrong by a fixed angle
about an axis away from the Sun line; `P0` is set either to match the true
error (large) or to understate it (small, 0.5 deg). NEES
(`dtheta^T P_theta^-1 dtheta`, expect ~3) measures whether the filter's own
uncertainty matches reality during the transient, not just whether it
eventually converges:

| Case | err at 0.5/1.5/5/27s [deg] | NEES at 0.5/1.5/5/27s |
|---|---|---|
| 5 deg error, P0=0.5 deg (matched-ish) | 5.00 / 0.64 / 0.17 / 0.11 | 99.3 / 13.6 / 4.2 / 2.8 |
| 5 deg error, P0=15 deg (matched) | 5.00 / 0.22 / 0.12 / 0.11 | 0.1 / 2.9 / 3.0 / 2.8 |
| 40 deg error, P0=0.5 deg (mismatched) | 39.19 / 8.65 / 2.56 / 0.11 | 6101.1 / 4199.4 / 732.5 / 2.8 |
| 40 deg error, P0=120 deg (matched) | 39.19 / 4.16 / 1.28 / 0.11 | 0.1 / 1061.6 / 184.4 / 2.8 |

![Bad initial attitude recovery](../attitude_estimation/results/bad_q0.png)

The true error converges in every case by 27 s. The filter's *claimed*
uncertainty does not track reality unless `P0` is set to roughly the true
initial error: an initial covariance that is too small produces NEES three
orders of magnitude above the consistent value of ~3, for several seconds,
even though the underlying estimate is already improving.

## Appendix G: Earth-Sensor Dropout, Scenario Detail

`mekf_earth_sensor_dropout_test.py` blinds the Earth/horizon sensor for
`t in [1000, 2500] s` (modeling TRMM's sun-interference failure mode [3]);
`predict()` keeps running on gyro alone, `correct()` is simply skipped.

Two spacecraft, same dropout window, same initial error: a static spacecraft
(`w_true = 0`, isotropic gyro-noise growth; no axis is structurally
special) and a commanded nadir-pointing spacecraft, where b1 is corrected
only indirectly: nadir pointing only observes b2/b3 directly, and b1's error
is reduced solely through the cross-axis correlation that repeated b2/b3
corrections seed into `P`. A dropout does not just pause b1's correction
like it pauses b2/b3 (which resume fully corrected the instant the sensor
returns); it removes the only mechanism available to correct b1.

The full time series (static top, nadir-pointing bottom) is the figure in
Section 3.4; the table there reports attitude error at dropout end, 500 s
after reacquisition, and end of run. The nadir-pointing b1 axis is still
roughly 5x larger than b2/b3 at the end of the run, confirming the
prediction that it recovers on a much slower timescale than the directly-
observed axes.

## Appendix H: Simulation Parameters and Noise Levels

**Mission-mode integration run (Section 5).** All estimation, control, and
actuation parameters used for the one-orbit closed-loop run, drawn from the
shared `spacecraft_params.py` / `config.py` files:

| Parameter | Value |
|---|---|
| Spacecraft inertia `I_b` | diag(10, 5, 7.5) kg·m^2 |
| Orbit altitude / `mu` | 350 km / 398600.4418 km^3/s^2 |
| Gyro angle random walk, `sigma_v` (MEKF Q) | 4.36e-5 rad/sqrt(s) |
| Gyro bias rate random walk, `sigma_u` (MEKF Q) | 1.45e-6 rad/s/sqrt(s) |
| Vector-sensor (Earth-horizon) accuracy, `sigma` (MEKF R) | 1/3 deg (1-sigma) |
| Initial attitude uncertainty | 0.1 deg (1-sigma) |
| Initial gyro-bias uncertainty | 1e-3 rad/s (1-sigma) |
| Estimator/dynamics step, `DT_EST` | 0.1 s |
| Control-law update period, `DT_CTRL` | 1.0 s |
| Rate gain `P` (`max(I_b * 2/120)`) | 0.1667 |
| Attitude gain `K` (`P^2 / I_b[1,1]`) | 5.556e-3 |
| Reaction-wheel torque limit, `TAU_MAX` | 0.025 N·m |
| Reaction-wheel speed limit, `W_RW_MAX` | 628.3 rad/s (6000 rpm) |
| Reaction-wheel rotor inertia, `J_RW` | 6.37e-4 kg·m^2 |
| Wheel momentum capacity | 0.4 N·m·s |

The attitude/rate gains are a standard second-order design (natural
frequency set by a 120 s target time constant, `K` and `P` solved from
`I_b` as shown), not independently hand-tuned per axis.

**Noise-parameter sourcing.** `sigma_v` is derived from a Sensonor STIM300
gyro's datasheet angle-random-walk spec (0.15 deg/sqrt(hr)); `sigma`
(vector-sensor accuracy) from a CubeSpace Earth Horizon Sensor's 1 deg
(3-sigma) spec. `TAU_MAX`/`W_RW_MAX`/`J_RW` are parametric sizing to a
representative microsat-class reaction wheel (momentum capacity ~0.4
N·m·s, comparable to commercial microsat wheel product lines), not a
specific datasheet, chosen so the wheel has enough margin for the
inertia above (Appendix D), not reverse-engineered from the mismatch it
replaced. The magnetic field model used elsewhere (Appendices B, C) is a
tilted-dipole approximation (low-degree IGRF terms), not the full IGRF
model; the orbit is circular two-body Keplerian, without J2 or drag.

**Isolated case-study tests (Appendices B, C, F, G).** Each case study is a
self-contained script with its own sensor noise model, deliberately
simple and sensor-specific, not the mission-mode run's shared Q/R. Values
differ across tests because each targets a different sensor and scenario,
not from inconsistency:

| Test | Gyro `sigma_g` | Sensor noise (1-sigma) | predict / correct period |
|---|---|---|---|
| MTB contamination (App. B) | 1e-3 rad/sqrt(s) | magnetometer 0.5 deg | 5.0 s / 5.0 s |
| Persistent bias (App. C) | 1e-3 rad/sqrt(s) | magnetometer 0.5 deg, sun 0.2 deg | 5.0 s / 5.0 s |
| Filter consistency (App. F) | 1e-3 rad/sqrt(s) | sun 0.2 deg, magnetometer 1.0 deg, star 0.05 deg | 0.01 s / 1.0 s |
| Earth-sensor dropout (App. G) | 1e-3 rad/sqrt(s) | Earth/nadir sensor 0.1 deg | 5.0 s / 5.0 s |

All case-study filters use the same gyro noise (`sigma_g = 1e-3 rad/sqrt(s)`)
and a measurement noise model `n = eta x v_hat` (Appendix A) with `eta`'s
standard deviation set to the sensor accuracy above.
