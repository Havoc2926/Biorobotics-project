import ulab
from ulab import numpy as np

def home_trajectory(current_pos,t_step,return_time=3):
    """
    INPUTS
        current_pos is a list containing the current q1 and q2 encoder positions [q1, q2]
        ticker_frequency is the frequency of the main ticker
        return_time is the time in second in which the end effector should return to home position

    OUTPUTS
        trajectory is a numpy matrix with 2 columns that contains the desired trajectory towards home position for both joints 
    """
    time_array = np.linspace(0, return_time, int((1/t_step) * return_time))

    q1_des = []
    q2_des = []

    for t in time_array:
        q1_des.append(current_pos[0] - (10 * current_pos[0] / (return_time**3)) * (t**3) +
                    (15 * current_pos[0] / (return_time**4)) * (t**4) -
                    (6 * current_pos[0] / (return_time**5)) * (t**5))

        q2_des.append(current_pos[1] - (10 * current_pos[1] / (return_time**3)) * (t**3) +
                    (15 * current_pos[1] / (return_time**4)) * (t**4) -
                    (6 * current_pos[1] / (return_time**5)) * (t**5))

    trajectory = np.array([[q1, q2] for q1, q2 in zip(q1_des, q2_des)])

    return trajectory

def vel_trajectory(current_pos,t_step,return_time=3):
    """
    INPUTS
        current_pos is a list containing the current q1 and q2 encoder positions [q1, q2]
        ticker_frequency is the frequency of the main ticker
        return_time is the time in second in which the end effector should return to home position

    OUTPUTS
        trajectory is a numpy matrix with 2 columns that contains the desired trajectory towards home position for both joints
    """
    time_array = np.linspace(0, return_time, int((1/t_step) * return_time))

    q1_des = []
    q2_des = []

    for t in time_array:
        q1_des.append(current_pos[0] - (10 * current_pos[0] / (return_time**3)) * (t**3) +
                    (15 * current_pos[0] / (return_time**4)) * (t**4) -
                    (6 * current_pos[0] / (return_time**5)) * (t**5))

        q2_des.append(current_pos[1] - (10 * current_pos[1] / (return_time**3)) * (t**3) +
                    (15 * current_pos[1] / (return_time**4)) * (t**4) -
                    (6 * current_pos[1] / (return_time**5)) * (t**5))

    trajectory = np.array([[q1, q2] for q1, q2 in zip(q1_des, q2_des)])

    return trajectory