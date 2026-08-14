"""
Reaction Wheel Pendulum LQR gain calculation.

This script captures the small linear model used as a starting point while
tuning the ESP32 firmware. It is not meant to prove that the final firmware
gains fall exactly out of the model.

Why the mismatch? The prototype is messy in the useful real-world way: SimpleFOC
voltage mode is not a calibrated torque source, the pivot has friction, the IMU
is offset from the pivot, and the final controller was nudged on the real rig.
So this script prints both the model-derived starting point and the bench-tuned
firmware values that actually balanced this build.

State convention:
    x = [psi, psi_dot, wheel_speed]

    psi = 0 at upright
    positive psi is the sign used by the firmware IMU convention
    input u is motor voltage in the SimpleFOC torque/voltage mode

The simple model is intentionally small. If you measure a different body
inertia, wheel inertia, motor voltage-to-torque constant, or sign convention,
change those values here and re-check the sign on the bench before flashing.
"""

from __future__ import annotations

import numpy as np
from scipy.linalg import solve_continuous_are


# Current hardware estimates used during the final tuning pass.
J1 = 4.946e-3      # kg m^2, body inertia about pivot; see firmware notes
JW = 2.94e-4       # kg m^2, wheel + rotor inertia estimate
MGL = 0.1356       # N m / rad small-angle gravity term

# Effective actuator gain. This is the shakiest number in this compact model:
# SimpleFOC voltage mode is a practical torque command, not a calibrated torque
# source. Change this if you identify motor/driver gain from telemetry.
KT_PER_VOLT = 5.0e-3

# LQR weights used for the initial solve described in the firmware comments.
Q = np.diag([100.0, 1.0, 0.01])
R = np.array([[1.0]])

# Linearized upright model:
#   J1 * psi_ddot = MGL * psi - tau
#   JW * wheel_accel = tau
A = np.array(
    [
        [0.0, 1.0, 0.0],
        [MGL / J1, 0.0, 0.0],
        [0.0, 0.0, 0.0],
    ]
)
B = np.array(
    [
        [0.0],
        [-KT_PER_VOLT / J1],
        [KT_PER_VOLT / JW],
    ]
)


def continuous_lqr(a: np.ndarray, b: np.ndarray, q: np.ndarray, r: np.ndarray) -> np.ndarray:
    """Solve continuous-time LQR and return K for u = -Kx."""
    p = solve_continuous_are(a, b, q, r)
    return np.linalg.inv(r) @ b.T @ p


if __name__ == "__main__":
    k_model = continuous_lqr(A, B, Q, R).reshape(-1)

    print("Model-derived starting point:")
    print(f"K = [{k_model[0]:.6f}, {k_model[1]:.6f}, {k_model[2]:.6f}]")
    print()
    print("Firmware tuned values that balanced this build:")
    print("K = [-93.5109, -12.9825, -0.238808]")
    print()
    print("If these differ, that is expected: the script is a model reference,")
    print("while the firmware values are the final bench-tuned values.")
    print()
    print("Install dependencies with: python -m pip install numpy scipy")
