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
    time_array_norm = np.linspace(0, 1, int((1/t_step) * return_time))

    q1 = current_pos[0]
    q2 = current_pos[1]

    coefficients = [1, 0, 0, -10, 15, -6]

    q1_des = desired(coefficients, time_array_norm, q1)
    q2_des = desired(coefficients, time_array_norm, q2)
    
    trajectory = np.column_stack((q1_des, q2_des))

    return trajectory


def vel_trajectory(final_pos,t_step,return_time=3):
    """
    INPUTS
        final_pos is a list containing the final desired q1 and q2 encoder positions [q1, q2]
        ticker_frequency is the frequency of the main ticker
        return_time is the time in second in which the end effector should return to home position

    OUTPUTS
        trajectory is a numpy matrix with 2 columns that contains the desired trajectory towards home position for both joints
    """
    time_array = np.linspace(0, return_time, int((1/t_step) * return_time))

    q1_des = []
    q2_des = []

    for t in time_array:
        q1_des.append((30 * final_pos[0] / (return_time**3)) * (t**2) 
                    - (60 * final_pos[0] / (return_time**4)) * (t**3)
                    + (30 * final_pos[0] / (return_time**5)) * (t**4))

        q2_des.append((30 * final_pos[1] / (return_time**3)) * (t**2)
                    - (60 * final_pos[1] / (return_time**4)) * (t**3)
                    + (30 * final_pos[1] / (return_time**5)) * (t**4))

    trajectory = np.array([[q1, q2] for q1, q2 in zip(q1_des, q2_des)])

    return trajectory


def ee_vel_trajectory(starting_pos,final_pos,current_pos,t_step,return_time=3):
    """
    INPUTS
        starting_pos is the position where we want the beginning of the line segment to be 
        final_pos is a list containing the final desired q1 and q2 encoder positions [q1, q2]
        current_pos is the position where the encoders currently are
        ticker_frequency is the frequency of the main ticker
        return_time is the time in second in which the end effector should return to home position

    OUTPUTS
        trajectory is a numpy matrix with 2 columns that contains the desired trajectory towards home position for both joints
    """
    time_array = np.linspace(0, return_time, int((1/t_step) * return_time))

    q1_des = []
    q2_des = []

    # Current to start:
    for t in time_array:
        q1_des.append((30 * (current_pos[0]-starting_pos[0]) / (return_time**3)) * (t**2) 
                    - (60 * (current_pos[0]-starting_pos[0]) / (return_time**4)) * (t**3)
                    + (30 * (current_pos[0]-starting_pos[0]) / (return_time**5)) * (t**4))

        q2_des.append((30 * (current_pos[1]-starting_pos[1]) / (return_time**3)) * (t**2)
                    - (60 * (current_pos[1]-starting_pos[1]) / (return_time**4)) * (t**3)
                    + (30 * (current_pos[1]-starting_pos[1]) / (return_time**5)) * (t**4))

    trajectory_current_to_start = np.array([[q1, q2] for q1, q2 in zip(q1_des, q2_des)])


    q1_des = []
    q2_des = []

    # Start to End
    for t in time_array:
        q1_des.append((30 * (starting_pos[0]-final_pos[0]) / (return_time**3)) * (t**2) 
                    - (60 * (starting_pos[0]-final_pos[0]) / (return_time**4)) * (t**3)
                    + (30 * (starting_pos[0]-final_pos[0]) / (return_time**5)) * (t**4))

        q2_des.append((30 * (starting_pos[1]-final_pos[1]) / (return_time**3)) * (t**2)
                    - (60 * (starting_pos[1]-final_pos[1]) / (return_time**4)) * (t**3)
                    + (30 * (starting_pos[1]-final_pos[1]) / (return_time**5)) * (t**4))


    trajectory_start_to_end = np.array([[q1, q2] for q1, q2 in zip(q1_des, q2_des)])    

    trajectory = np.array(list(trajectory_current_to_start) + list(trajectory_start_to_end))

    return trajectory



def desired(coeffs, t_norm, start_var):
    """
    Compute a scaled polynomial of t_norm.

    For a given list of coefficients `coeffs = [c0, c1, ..., cn-1]`, this function
    evaluates the polynomial:

        P(t) = c0 + c1*t + c2*t^2 + ... + cn-1*t^(n-1)

    at each element of `t_norm` (which can be a number or an array/list), 
    and then scales the result by `start_var`:

        desired_output(t) = start_var * P(t)

    Parameters:
    -----------
    coeffs : list or array-like
        Coefficients of the polynomial, ordered from lowest to highest power.
    t_norm : float, list, or np.array
        The variable(s) at which to evaluate the polynomial.
    start_var : float
        Scaling factor applied to the polynomial result.

    Returns:
    --------
    desired_output : float or np.array
        The scaled polynomial evaluated at `t_norm`.
    """
    desired = sum(coeffs[i] * (np.array(t_norm) ** (i)) for i in range(len(coeffs)))
    desired_output = start_var * desired
    return desired_output
