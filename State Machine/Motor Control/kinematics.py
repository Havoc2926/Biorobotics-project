from ulab import numpy as np

pinion_radius = 0.025

## Standard rotation matrix (offset theta by pi/2 to fit kinematics ref configuration):
def Rz(theta):
    c = np.cos(theta - (np.pi/2))
    s = np.sin(theta - (np.pi/2))
    return np.array([[c, -s],
                     [s,  c]])

## Calculate Jacobian function (2x2 Jacobian: p_dot = J * [theta_dot, L_dot]^T): 
def jacobian(theta, L, r=(0, 0)):
    r_vec = np.array([r[0] + L, r[1]])
    R = Rz(theta)
    S = np.array([[0, -1],
                  [1,  0]])

    # Calculate matrix components
    J_theta = np.dot(R, np.dot(S, r_vec))  # shape (2,)
    J_L = np.dot(R, np.array([1.0, 0.0]))  # shape (2,)

    # Build matrix
    J = np.array([
        [J_theta[0], J_L[0]],
        [J_theta[1], J_L[1]]
    ])
    return J

## Compute [theta_dot, L_dot]^T from desired ee velocity (p_dot)
def joint_velocities_from_end_velocity(encoder_turns_1, encoder_turns_2, p_dot, r=(0, 0)):

    theta = encoder_turns_1 * 2 * np.pi
    L = encoder_turns_2 * 2 * np.pi * pinion_radius +0.1

    # Compute Jacobian
    J = jacobian(theta, L, r)

    # Manual inverse for 2x2 matrix
    det = J[0,0]*J[1,1] - J[0,1]*J[1,0]
    if abs(det) < 1e-5:                     # Avoid dividing by 0
        raise ValueError("Jacobian singular at this pose.")
    J_inv = (1.0 / det) * np.array([
        [ J[1,1], -J[0,1]],
        [-J[1,0],  J[0,0]]
    ])

    # q_dot = J_inv * p_dot
    q_dot = np.dot(J_inv, p_dot)
    
    return q_dot


def forward_kinematics(encoder_turns_1, encoder_turns_2, r=(0, 0)):
    theta = (encoder_turns_1 * 2 * np.pi) + (np.pi/2)
    L = encoder_turns_2 * 2 * np.pi * pinion_radius

    """
    Homogeneous transform and end effector position.
    H is 3x3, p is 2x1 vector (x,y).
    """
    r_vec = np.array([r[0] + L, r[1]])

    c = np.cos(theta)
    s = np.sin(theta)
    R = np.array([[c, -s],
                  [s,  c]])
    p = np.array([
        R[0,0]*r_vec[0] + R[0,1]*r_vec[1],
        R[1,0]*r_vec[0] + R[1,1]*r_vec[1]
    ])

    H = np.zeros((3,3))
    H[0,0] = R[0,0];  H[0,1] = R[0,1]
    H[1,0] = R[1,0];  H[1,1] = R[1,1]
    H[0,2] = p[0];    H[1,2] = p[1]
    H[2,2] = 1.0

    return p