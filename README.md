# Spacecraft ADCS

![Python](https://img.shields.io/badge/python-3.12-blue)
![NumPy](https://img.shields.io/badge/numpy-✓-013243)
![SciPy](https://img.shields.io/badge/scipy-✓-8CAAE6)
![Matplotlib](https://img.shields.io/badge/matplotlib-✓-11557c)

<p align="center">
  <img src="attitude_estimation/spacecraft_animation_smooth.gif" alt="Mission-mode animation" width="720">
</p>

*Mission mode over one LEO orbit: the spacecraft switches between sun-pointing,
nadir-pointing, and comms-relay attitudes while the MEKF (faded/dashed axes)
tracks the true attitude (solid axes) using only noisy sensor measurements.*

**Sensors modeled**: gyroscope (rate + random-walk bias), magnetometer, sun
sensor, nadir/earth-horizon sensor, star tracker.
**Actuators modeled**: 4-wheel reaction-wheel pyramid (torque/speed limits,
per-wheel misalignment, fault injection).

The torque the controller computes in the animation above isn't applied as an
idealized push -- it's allocated to that reaction-wheel pyramid, shown below
running its own standalone maneuver demo:

<p align="center">

https://github.com/user-attachments/assets/a0694838-63f0-421e-96b8-87973ac42316

</p>

*The same wheel-allocation and saturation logic driving the mission-mode torque
above, isolated here with its own commanded maneuver and a mid-flight wheel
failure.*

### Abstract

A from-scratch spacecraft Attitude Determination and Control System (ADCS): a
Multiplicative EKF estimates 3-axis attitude from simulated gyro and
vector-sensor data, a controller turns that estimate into a torque command, and
a 4-wheel reaction-wheel pyramid (with saturation, misalignment, and fault
injection) turns that torque command into real motion -- closing the loop from
"what sensors say" to "where the spacecraft actually points."

### Introduction

A satellite has to solve three problems every control cycle: figure out where
it's actually pointing (estimation), decide where it *should* be pointing and
by how much to correct (control), and physically make that correction happen
through hardware that has real limits (actuation). This repo implements all
three as one pipeline -- orbit propagation with mode switching
(sun-pointing / nadir-pointing / comms relay), MEKF-driven attitude estimation,
and reaction-wheel torque allocation -- plus an isolated test suite probing
where each layer's assumptions break down.

## System Architecture

Each control cycle closes a single estimation-control-actuation loop:

1. **Estimation.** The MEKF propagates the attitude quaternion using
   gyro-measured rate and a random-walk bias state, then corrects the estimate
   against a vector-sensor measurement (nadir, sun, or star-tracker direction),
   producing an attitude and rate estimate.
2. **Control.** A PD law forms the attitude and rate error against the active
   mission-mode reference (sun-pointing / nadir-pointing / comms-relay) and
   outputs a commanded body torque, `u_cmd`.
3. **Allocation.** `u_cmd` is distributed across the four reaction wheels via
   the Moore-Penrose pseudoinverse of the pyramid geometry,
   `τ_rw = pinv(A^T) · u_cmd`, where `A` is the 4×3 matrix of wheel spin axes.
4. **Actuation.** Each wheel's torque is clipped by its own speed and torque
   limits -- a saturated wheel still accepts torque that decelerates it --
   passed through a fixed per-wheel misalignment, and summed back into a
   body-frame torque that drives the rigid-body dynamics the MEKF estimates
   from, closing the loop.

`spacecraft_params.py` defines the inertia and reaction-wheel momentum budget
shared by both the estimation/dynamics layer and the actuation layer, so steps
1 and 3-4 act on a single consistent spacecraft model.

## Navigating the repo

```
spacecraft-adcs/
├── main.py                  # entry point -- thin wrapper into mission mode
├── spacecraft_params.py     # shared mass/inertia definition
├── attitude_estimation/     # orbit + mission modes + MEKF estimation
│   └── mission_mode.py
└── reaction_wheels/         # standalone actuation-layer demo
    └── demo.py
```

| Path | What it is | Run it |
|---|---|---|
| `main.py` | Entry point -- thin wrapper into mission mode | `python3 main.py` |
| [`attitude_estimation/`](attitude_estimation/README.md) | Orbit + mission modes + MEKF estimation | `python3 attitude_estimation/mission_mode.py` |
| [`reaction_wheels/`](reaction_wheels/README.md) | Standalone actuation-layer demo | `python3 reaction_wheels/demo.py` |
| `spacecraft_params.py` | Shared mass/inertia definition | -- |

Each subproject's README covers its own findings, config, and test suite in
depth -- this page is the map, not the manual. For the full write-up as a
paper (same findings, IEEE two-column format, derivations in the appendices),
see [`report/report.pdf`](report/report.pdf); a Markdown version is at
[`report/REPORT.md`](report/REPORT.md).

## How to Run

```bash
pip install numpy pandas matplotlib scipy
python3 main.py
```

## Tests

```bash
cd attitude_estimation && pytest -v
```

`reaction_wheels/` has no automated test suite -- it's validated via `demo.py`'s
own convergence/saturation metrics, reported in its README.

## References

- Crassidis, J. L., & Markley, F. L. *Fundamentals of Spacecraft Attitude
  Determination and Control*. Springer, 2014.
- Wie, B. *Space Vehicle Dynamics and Control*. AIAA, 2008.
- Andrews, S. F., Bilanow, S. "Recent Flight Results of the TRMM Kalman Filter."
  NASA Goddard.
