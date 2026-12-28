"""Single source of truth for the physical spacecraft modeled across this repo's
attitude_estimation/ and reaction_wheels/ subprojects. Before this file existed,
each subproject picked its own inertia independently -- attitude_estimation's
I_b = diag([10, 5, 7.5]) kg*m^2 vs. reaction_wheels' geometry-derived ~0.00257
kg*m^2 (a 2.6kg CubeSat), a ~2000-4000x mismatch per axis that went unnoticed
until reaction_wheels' wheels, sized for the tiny CubeSat, saturated almost
immediately when actually driving the much larger body in mission mode.

I_b is unchanged from attitude_estimation's original value -- that's the real
mission spacecraft. M_TOTAL/SIDE are a representative, order-of-magnitude-
consistent smallsat bus (not a rigorous geometric back-derivation of I_b, which
was always hand-picked rather than geometry-derived) -- used only for
visualization scale and as sizing context for the reaction-wheel momentum budget.
"""
import numpy as np

I_b = np.diag([10.0, 5.0, 7.5])  # spacecraft inertia matrix [kg*m^2]

M_TOTAL = 120.0  # representative smallsat bus mass [kg]
SIDE = 0.6       # representative characteristic body dimension [m]
