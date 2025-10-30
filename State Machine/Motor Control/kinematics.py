import ulab
from ulab import numpy as np

pinion_radius = 0.025

def joint_velocities_from_end_velocity(encoder_turns_1, encoder_turns_2, p_dot, r=(0, 0)):
    """
    Compute [theta_dot, L_dot] from desired end-effector velocity p_dot
    Safely handles near-zero q2 and singular configurations.
    """
    # Convert encoder turns to joint variables
    q1 = encoder_turns_1 * 2 * np.pi
    q2 = 2 * np.pi * pinion_radius * encoder_turns_2

    # Compute auxiliary term

    # Add small epsilon to prevent division by zero
    eps = 1e-3
    if abs(q2) < eps:
        q2 = eps


    # Build inverse Jacobian
    inverse_jacobian_raw = np.array([
        [ (-np.sin(q1) / q2),   (np.cos(q1) / q2) ],
        [ (np.cos(q1)),          (np.sin(q1))        ]
    ])

    # Use np.dot instead of @ for ulab compatibility
    result = np.dot(inverse_jacobian_raw, p_dot)
    return result
