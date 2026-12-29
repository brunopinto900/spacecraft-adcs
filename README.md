# Spacecraft ADCS: MEKF, Fault Detection and Reaction-Wheel Control

![Python](https://img.shields.io/badge/python-3.10%2B-blue) ![License](https://img.shields.io/badge/license-MIT-green)

A closed-loop spacecraft Attitude Determination and Control System in simulation. A Multiplicative Extended Kalman Filter (MEKF) estimates attitude from gyro and vector-sensor measurements, a PD controller turns the attitude error into a torque command, and a 4-wheel reaction-wheel pyramid delivers the torque on a 350 km LEO orbit. Failure scenarios are modeled after anomalies in NASA's TRMM flight report (Andrews & Bilanow).

**Report:** [report/REPORT.md](https://github.com/brunopinto900/spacecraft-adcs/blob/main/report/REPORT.md) (derivations, tables and experiments). A PDF is in [report/report.pdf](https://github.com/brunopinto900/spacecraft-adcs/blob/main/report/report.pdf).

![Mission-mode 3D simulation](https://github.com/brunopinto900/spacecraft-adcs/blob/main/media/mission_mode_animation.gif)

## Key results

**1. A sensor dropout hurts the nadir axis most.** On a nadir-pointing spacecraft, b1 is only corrected through covariance cross-terms from the b2 and b3 updates. When the Earth sensor drops out, that correction path disappears. Across 50 seeds, the b1 error has a std of 2.2° at dropout end, against 0.1° on b2 and b3, and a 1.7° spread at the end of the run.

![Earth-sensor dropout](https://github.com/brunopinto900/spacecraft-adcs/blob/main/attitude_estimation/results/mekf_earth_sensor_dropout.png)

**2. A filter can converge and still report the wrong uncertainty.** With a 40° initial attitude error and an overconfident P₀ (0.5°), the estimate recovers, but NEES reaches about 6100 where it should be near 3.

![Bad initial attitude recovery](https://github.com/brunopinto900/spacecraft-adcs/blob/main/attitude_estimation/results/bad_q0.png)

**3. An overconfident P₀ can lock a gated filter out of its own corrections.** With a 10° initial error and σ₀ = 0.5°, the first correction is rejected and the filter rejects 284 consecutive steps. With a consistent P₀ there are 0 false rejections in 2081 steps. Forcing an update after K consecutive rejections bounds the lockout.

![Gate comparison](https://github.com/brunopinto900/spacecraft-adcs/blob/main/attitude_estimation/results/mahalanobis_vs_euclidean_rejection.png)

**Smaller results**
- The NIS of a unit-vector sensor is about 2.0, in place of 3.0, because its innovation has 2 degrees of freedom. A raw 3-D measurement gives 3.0.
- At matched false-alarm rate, Mahalanobis and Euclidean gates have the same ROC for contamination from 0.5 to 20x the sensor noise.
- A single sensor cannot detect its own constant bias. A second sensor makes it visible in the NIS.
- A consistent NIS does not mean the innovation is white.
- One-orbit closed-loop run: attitude error mean 0.18°, 95th percentile 0.47°. No wheel saturates.

## Mission modes

- **Init**: startup before the first mode decision.
- **Nadir**: points at the Earth.
- **Sun**: points at the Sun.
- **Comms**: points at a relay satellite in GEO.

Reference attitudes come from Direction Cosine Matrices, the attitude error is a Modified Rodrigues Parameter (MRP), and the PD controller tracks the reference in every mode.

## Reaction-wheel actuation

![Reaction wheel maneuver demo](https://github.com/brunopinto900/spacecraft-adcs/blob/main/media/cubesat_sim.gif)

A 4-wheel pyramid delivers the commanded torque via Moore-Penrose pseudoinverse allocation, with per-wheel speed and torque saturation and fault-tolerant reallocation on wheel failure. Details: [reaction_wheels/README.md](https://github.com/brunopinto900/spacecraft-adcs/blob/main/reaction_wheels/README.md).

## Quick start

```bash
pip install -r requirements.txt
pytest -v                 # unit tests
python3 main.py           # mission-mode simulation
```

## Tests

- **Frames:** orthonormality, axis definitions, continuity, inverse transform and angular rate for the Hill-frame references.
- **Estimator:** MEKF Jacobians against finite differences, and rotation cases against exact quaternion kinematics.
- **Consistency:** NEES and NIS checks on the filter's reported uncertainty.

## Reproducing the experiments

Most report tables and figures come from one script each, with fixed seeds.

| Report section | Script |
|---|---|
| Sec. 3.2, App. B: MTB contamination and gates | `magnetometer_mtb_contamination_test.py` |
| App. B: false-alarm rates | `empirical_vs_nominal_far_test.py` |
| App. B: lockout | `init_lockout_test.py` |
| App. B: ROC at matched false-alarm rate | `roc_matched_far_test.py` |
| App. A: leakage check | `open_loop_innovation_log.py` |
| App. A, Sec. 3.5: innovation whiteness (TMI) | `magnetometer_tmi_disturbance_test.py` |
| Sec. 3.4, App. G: dropout, single seed | `mekf_earth_sensor_dropout_test.py` |
| Sec. 3.4: dropout, 50 seeds | `mekf_earth_sensor_dropout_monte_carlo.py` |
| Sec. 5: mission-mode run | `main.py` |

## Repository layout

```
main.py                  mission-mode simulation
spacecraft_params.py     spacecraft inertia and mass shared by both subprojects
attitude_estimation/     MEKF, failure-mode tests, results/, and the pytest suite (tests/)
reaction_wheels/         reaction-wheel dynamics, controller, and allocation/saturation
report/                  REPORT.md, the LaTeX source, and report.pdf
media/                   GIFs and images used by the READMEs
```

## Configuration

`config.py` holds the main parameters.

**Planet and orbit**
- `R_planet`: planet radius in km (6378.137, Earth).
- `h`: orbit altitude in km (350).
- `mu`: gravitational parameter in km³/s² (398600.4418).
- `r_LEO`: `R_planet + h` (6728.137 km).
- `r_GEO`: relay satellite orbit radius for Comms mode (42164.0 km).

**Display** (`ANIM_3D` and `SHOW_ATTITUDE` are mutually exclusive)
- `PLOT_OFFLINE`: plot attitude, rate error, references and control effort after the run. Default False.
- `ANIM_3D`: 3D animation. Default False.
- `SHOW_ATTITUDE`: attitude visualization. Default True.

## Limitations

Everything is simulated. The magnetic field is a tilted dipole, the orbit is circular two-body (no J2 or drag), and reaction-wheel desaturation is not implemented.

## Credits

Failure scenarios are modeled after S. F. Andrews and S. Bilanow, "Recent Flight Results of the TRMM Kalman Filter," NASA Goddard Space Flight Center ([NTRS 20020087949](https://ntrs.nasa.gov/citations/20020087949)).

## License

MIT. See `LICENSE`.