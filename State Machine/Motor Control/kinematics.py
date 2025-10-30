import ulab
from ulab import numpy as np
    
def Rz(theta):
    """2D rotation matrix about z by theta"""
    c = np.cos(theta)
    s = np.sin(theta)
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
    J_theta = R @ (S @ r_vec)
    J_L = R @ np.array([1.0, 0.0])
    return np.column_stack((J_theta, J_L))
    
def joint_velocities_from_end_velocity(theta, L, p_dot, r=(0, 0)): #current theta, curr L, p_dot: desired end-effector velocity, r: offset
    J = jacobian(theta, L, r)
    if np.linalg.matrix_rank(J) < 2:
        raise ValueError("Jacobian singular at this pose.")
    return np.linalg.solve(J, p_dot)