"""Mission-mode entry point: orbit propagation with mode switching (sun-pointing /
nadir-pointing / comms) driven by a Multiplicative EKF attitude estimate, run from
the repo root for discoverability. The actual implementation lives in
attitude_estimation/mission_mode.py -- see attitude_estimation/ for the full
isolated-subsystem test suite (sensor models, fault modes, Monte Carlo consistency
checks) this integrates, and reaction_wheels/ for the actuator-layer control demo
not yet wired into this loop.
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "attitude_estimation"))

from mission_mode import main

if __name__ == "__main__":
    main()
