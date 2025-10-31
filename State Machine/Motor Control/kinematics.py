from ulab import numpy as np

pinion_radius = 0.025

def Rz(theta):
    """2D rotation matrix about z by theta"""
    c = np.cos(theta - (np.pi/2))
    s = np.sin(theta - (np.pi/2))
    return np.array([[c, -s],
                     [s,  c]])

def jacobian(theta, L, r=(0, 0)):
    """
    2x2 Jacobian: p_dot = J * [theta_dot, L_dot]^T
    """
    r_vec = np.array([r[0] + L, r[1]])
    R = Rz(theta)
    S = np.array([[0, -1],
                  [1,  0]])

    # ulab doesn’t support @ so use np.dot
    J_theta = np.dot(R, np.dot(S, r_vec))  # shape (2,)
    J_L = np.dot(R, np.array([1.0, 0.0]))  # shape (2,)

    # Manually build 2x2 matrix (each column)
    J = np.array([
        [J_theta[0], J_L[0]],
        [J_theta[1], J_L[1]]
    ])
    return J

def joint_velocities_from_end_velocity(encoder_turns_1, encoder_turns_2, p_dot, r=(0, 0)):
    """
    Compute [theta_dot, L_dot] from desired end-effector velocity p_dot
    Safely handles near-zero Jacobian.
    """
    theta = encoder_turns_1 * 2 * np.pi
    L = encoder_turns_2 * 2 * np.pi * pinion_radius +0.1

    # Compute Jacobian
    J = jacobian(theta, L, r)

    # Manual inverse for 2x2 matrix
    det = J[0,0]*J[1,1] - J[0,1]*J[1,0]
    if abs(det) < 1e-5:
        raise ValueError("Jacobian singular at this pose.")

    J_inv = (1.0 / det) * np.array([
        [ J[1,1], -J[0,1]],
        [-J[1,0],  J[0,0]]
    ])

    # Compute q_dot = J_inv * p_dot
    q_dot = np.dot(J_inv, p_dot)

    print(J_inv)

    q_dot_encoders = [0,0]

    q_dot_encoders[0] = q_dot[0]/(2*np.pi)
    q_dot_encoders[1] = (q_dot[1]-0.1)/(2*np.pi*pinion_radius)

    q_dot_encoders[0] = q_dot[0]
    q_dot_encoders[1] = q_dot[1]


    #print(q_dot, q_dot_encoders)
    return q_dot