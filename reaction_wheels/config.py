"""
Configuration file for spacecraft attitude control simulation.
Contains all physical parameters, limits, and simulation settings.
"""
import os
import sys
import numpy as np

# Spacecraft mass/inertia/size are shared with attitude_estimation/ via the
# repo-root spacecraft_params.py -- see that file's docstring. Previously this
# file derived its own I from a 2.6kg/10cm CubeSat geometry, ~2000-4000x smaller
# per axis than attitude_estimation's spacecraft; the reaction wheels below are
# sized for the shared (larger) body instead.
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from spacecraft_params import I_b, M_TOTAL, SIDE

# =========================================================
# Spacecraft Physical Parameters
# =========================================================

M_RW = 0.13 * (M_TOTAL / 2.6)  # reaction wheel mass, scaled with the shared bus mass [kg]

# Geometric parameters
RW_OFFSET = 0.3 * SIDE  # distance of wheel mass from COM [m]

# Wheel geometric parameters (visualization only -- scaled with SIDE)
WHEEL_RADIUS = 0.05 * SIDE     # reaction wheel radius [m]
WHEEL_THICKNESS = 0.025 * SIDE # reaction wheel thickness [m]

# =========================================================
# Inertia
# =========================================================

# Spacecraft inertia -- imported directly from spacecraft_params.I_b, not
# re-derived from mass/geometry (I_b was always hand-picked, not geometry-
# derived, even before this file existed).
I = I_b
I_INV = np.linalg.inv(I)

# =========================================================
# Reaction Wheel Configuration
# =========================================================

# Pyramid reaction wheel axes (normalized)
RW_AXES = np.array([[1,1,1], [1,-1,-1], [-1,1,-1], [-1,-1,1]], dtype=float)
RW_AXES = np.array([v/np.linalg.norm(v) for v in RW_AXES])

# =========================================================
# Reaction Wheel Limits
# =========================================================
# Re-grounded for the shared, ~120kg-class smallsat body (was sized for a 2.6kg
# CubeSat before). Representative microsat-class reaction wheel figures (e.g. in
# the spirit of Sinclair Interplanetary / Blue Canyon microsat wheel lines) --
# AI-recalled representative values, not read from a live datasheet this
# session; verify against a real datasheet before treating as authoritative.
# Target momentum capacity ~0.4 N*m*s: a modest real slew for this body (90deg
# in ~60s, I~10 kg*m^2) needs ~0.26 N*m*s, comfortably under this budget.
TAU_MAX = 0.025          # maximum torque per wheel [N·m]
RPM_MAX = 6000.0         # maximum wheel speed [RPM]
W_RW_MAX = RPM_MAX * 2 * np.pi / 60  # maximum wheel speed [rad/s]
H_RW_MAX = 0.4           # target per-wheel momentum capacity [N*m*s]
J_RW = H_RW_MAX / W_RW_MAX  # rotor spin inertia, sized to hit the momentum target

# =========================================================
# Controller Parameters
# =========================================================
# Retuned for the shared body: the old T_SETTLE=6s demanded far more torque than
# any reasonably-sized wheel can deliver at this inertia (real spacecraft slews
# of this size realistically take tens of seconds, not single-digit seconds).
T_SETTLE = 30.0         # desired settling time [seconds]
ZETA = 0.9              # damping ratio (slightly higher than critical to curb overshoot)

# =========================================================
# Simulation Parameters
# =========================================================

DT = 0.1                # simulation time step [seconds]
T_TOTAL = 60             # total simulation time [seconds]
T_COMMAND = 2.0         # time when attitude command is issued [seconds]
T_FAILURE = 10.0        # time when RW failure occurs [seconds]
FAILURE_DURATION = 15.0 # duration of RW failure [seconds]

# =========================================================
# Desired Attitude (Euler Angles)
# =========================================================

ROLL_DESIRED = np.deg2rad(20)   # desired roll angle [radians]
PITCH_DESIRED = np.deg2rad(90)  # desired pitch angle [radians]
YAW_DESIRED = np.deg2rad(60)    # desired yaw angle [radians]

# =========================================================
# Visualization Parameters
# =========================================================

FIGURE_SIZE = (100, 100)        # figure size for plots
ANIMATION_INTERVAL = 1          # animation interval [ms]
AXIS_LIMIT = 1.5 * SIDE          # 3D axis limits [m]
AXIS_LENGTH = 1.2 * SIDE         # reference frame axis length [m]
