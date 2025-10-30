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
    time_array_norm = np.linspace(0, 1, int((1/t_step) * return_time))
    
    q1_dot = final_pos[0] / return_time
    q2_dot = final_pos[1] / return_time

    coefficients = [0, 0, 30, -60, 30]

    q1_des = desired(coefficients, time_array_norm, q1_dot)
    q2_des = desired(coefficients, time_array_norm, q2_dot)
    
    trajectory = np.column_stack((q1_des, q2_des))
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

    # Calculate trajectory from current to start using velocity 
    q1 = (current_pos[0]-starting_pos[0])
    q2 = (current_pos[1]-starting_pos[1])
    q = [q1, q2]

    trajectory_current_to_start = vel_trajectory(q,t_step,return_time)


    # Calculate trajectory from start to end using velocity 
    q1 = (starting_pos[0]-final_pos[0])
    q2 = (starting_pos[1]-final_pos[1])
    q = [q1, q2]

    trajectory_start_to_end = vel_trajectory(q,t_step,return_time)


    # Final trajectory is both trajectories combined
    trajectory = np.vstack((trajectory_current_to_start, trajectory_start_to_end))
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
