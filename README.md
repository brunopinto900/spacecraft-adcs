# Spacecraft ADCS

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

## See it in action

![Mission-mode animation](attitude_estimation/spacecraft_animation_smooth.gif)

*Mission mode over one LEO orbit: the spacecraft switches between sun-pointing,
nadir-pointing, and comms-relay attitudes while the MEKF (faded/dashed axes)
tracks the true attitude (solid axes) using only noisy sensor measurements.*

The torque the controller computes in the animation above isn't applied as an
idealized push -- it's allocated to an actual 4-wheel reaction-wheel pyramid,
shown below running its own standalone maneuver demo:

![Reaction wheel demo](media/simulation_image.png)

https://github.com/user-attachments/assets/a0694838-63f0-421e-96b8-87973ac42316

*The same wheel-allocation and saturation logic driving the mission-mode torque
above, isolated here with its own commanded maneuver and a mid-flight wheel
failure.*

## How the pieces connect

- **Estimation -> control**: the MEKF's attitude estimate (quaternion, reduced
  to an MRP error state) and bias-corrected rate feed a PD-style controller that
  outputs a 3-axis torque command each control step.
- **Control -> actuation**: that torque command is projected onto the 4 wheel
  spin axes via the Moore-Penrose pseudoinverse of the pyramid geometry
  (`pinv(RW_AXES.T)`), giving each wheel's commanded torque.
- **Actuation -> plant**: each wheel's torque is clipped by its own speed/torque
  limits (a saturated wheel still accepts torque that would spin it back down),
  passed through a fixed per-wheel misalignment, and summed back into body-frame
  torque that drives the rigid-body dynamics the MEKF is estimating from --
  closing the loop.
- **Shared ground truth**: `spacecraft_params.py` is the one place both the
  plant's inertia and the reaction wheels' momentum budget are defined, so the
  wheels are actually sized for the body they're driving (they weren't,
  originally -- a ~2000-4000x inertia mismatch between the two subprojects had
  to be found and fixed).

## Navigating the repo

| Path | What it is | Run it |
|---|---|---|
| `main.py` | Entry point -- thin wrapper into mission mode | `python3 main.py` |
| [`attitude_estimation/`](attitude_estimation/README.md) | Orbit + mission modes + MEKF estimation | `python3 attitude_estimation/mission_mode.py` |
| [`reaction_wheels/`](reaction_wheels/README.md) | Standalone actuation-layer demo | `python3 reaction_wheels/demo.py` |
| `spacecraft_params.py` | Shared mass/inertia definition | -- |

Each subproject's README covers its own findings, config, and test suite in
depth -- this page is the map, not the manual.

## How to Run

```bash
pip install numpy pandas matplotlib scipy
python3 main.py
```

## Tests

```bash
cd attitude_estimation && pytest -v
```

## References

- Crassidis, J. L., & Markley, F. L. *Fundamentals of Spacecraft Attitude
  Determination and Control*. Springer, 2014.
- Wie, B. *Space Vehicle Dynamics and Control*. AIAA, 2008.
- Andrews, S. F., Bilanow, S. "Recent Flight Results of the TRMM Kalman Filter."
  NASA Goddard.
