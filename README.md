# Spacecraft ADCS

A from-scratch spacecraft Attitude Determination and Control System: orbit
propagation with mission-mode switching, closed-loop attitude estimation
(MEKF), and reaction-wheel actuation -- three layers, wired together end to end.

![Mission-mode animation](attitude_estimation/spacecraft_animation_smooth.gif)

![Reaction wheel demo](media/simulation_image.png)

https://github.com/user-attachments/assets/a0694838-63f0-421e-96b8-87973ac42316

## How the pieces connect

```
main.py  -->  attitude_estimation/mission_mode.py
                 |   orbit propagation, mode switching
                 |   (SUN_MODE / NADIR_MODE / COMMS_MODE)
                 |
                 |-- MEKF estimates attitude from sensors (mag, sun, earth, star tracker)
                 |     --> feeds the controller's attitude error
                 |
                 '-- controller's commanded torque is allocated to
                     reaction_wheels/ (pyramid config, saturation, misalignment)
                     instead of applied as an idealized torque directly
```

- **`main.py`** (this directory) -- thin entry point into `attitude_estimation/mission_mode.py`.
- **[`attitude_estimation/`](attitude_estimation/README.md)** -- the estimation layer. Runs
  standalone too: `python3 attitude_estimation/mission_mode.py`.
- **[`reaction_wheels/`](reaction_wheels/README.md)** -- the actuation layer mission mode
  drives. Runs standalone, deterministically, with no estimation involved:
  `python3 reaction_wheels/demo.py`.
- **`spacecraft_params.py`** -- the single shared mass/inertia definition both layers above
  are built around, so the wheels are actually sized for the body they're driving.

**Quaternion convention note**: `attitude_estimation/` uses scalar-last
`[qx, qy, qz, qw]`; `reaction_wheels/` uses scalar-first `[q0, q1, q2, q3]`. Not a
bug -- each subproject is internally consistent, but worth knowing before reading
across both.

## Features
- **Orbital mechanics**: orbital elements, inertial/Hill frame transforms.
- **Mission modes**: Init / Nadir-pointing / Sun-pointing / Comms, each with its own reference attitude.
- **Attitude estimation**: MEKF fusing gyro + vector sensors; see [`attitude_estimation/README.md`](attitude_estimation/README.md) for findings.
- **Actuation**: reaction-wheel pyramid allocation, saturation, fault injection; see [`reaction_wheels/README.md`](reaction_wheels/README.md).
- **Visualization**: offline plots and 3D animation (DCM/MRP attitude, sensor vectors, Earth/Sun/stars).

## How to Run

```bash
pip install numpy pandas matplotlib scipy
python3 main.py                              # mission mode: orbit + MEKF estimation + reaction wheels
python3 attitude_estimation/mission_mode.py  # same thing, run directly
python3 reaction_wheels/demo.py              # standalone reaction-wheel actuator demo
```

## Tests

```bash
cd attitude_estimation && pytest -v
```

Covers orbit-frame orthonormality/continuity, mission-mode axis definitions, and
the estimation layer's own sensor/fault-mode suite (see
[`attitude_estimation/README.md`](attitude_estimation/README.md)).

## Configure

`attitude_estimation/config.py` controls planet/orbit parameters (altitude, GEO
relay radius), mission thresholds, and visualization toggles (`PLOT_OFFLINE`,
`ANIM_3D`, `SHOW_ATTITUDE` -- mutually exclusive). `spacecraft_params.py`
controls the shared mass/inertia. `reaction_wheels/config.py` controls wheel
torque/speed limits and controller tuning.

## More

- [`attitude_estimation/README.md`](attitude_estimation/README.md) -- MEKF design, how to run it standalone, test suite, key findings.
- [`reaction_wheels/README.md`](reaction_wheels/README.md) -- actuation layer, saturation/fault handling, how to run standalone.
