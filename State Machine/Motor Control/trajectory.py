import ulab
from ulab import numpy as np



def home_trajectory(current_pos, t_step, return_time=3):
    """
    Generates a smooth *position trajectory* for both joints to move 
    from the current position to the home (zero) position over `return_time` seconds.

    The trajectory follows a fifth-order (quintic) polynomial with normalized time (0→1),
    ensuring zero initial and final velocity/acceleration (minimum-jerk motion).

    INPUTS
    -------
    current_pos : list [q1, q2]
        Current encoder positions for both joints.
    t_step : float
        Time step between samples (in seconds).
    return_time : float, optional (default=3)
        Duration of the motion in seconds.

    OUTPUTS
    --------
    trajectory : np.ndarray
        Nx2 array, where each column represents the desired position trajectory
        for joint 1 and joint 2 respectively.
    """
    # Create normalized time array [0 → 1] over the motion duration
    time_array_norm = np.linspace(0, 1, int((1 / t_step) * return_time))

    # Extract current joint positions
    q1 = current_pos[0]
    q2 = current_pos[1]

    # Quintic polynomial coefficients for smooth position profile:
    # q(t) = 1 - 10t^3 + 15t^4 - 6t^5
    coefficients = [1, 0, 0, -10, 15, -6]

    # Compute desired joint trajectories
    q1_des = desired(coefficients, time_array_norm, q1)
    q2_des = desired(coefficients, time_array_norm, q2)

    # Stack both joint trajectories column-wise into a single 2D array
    trajectory = np.column_stack((q1_des, q2_des))
    return trajectory



def vel_trajectory(final_pos, t_step, return_time=3):
    """
    Generates a smooth *velocity trajectory* for both joints that would 
    drive the system from the start to the final position over `return_time` seconds.

    The profile used corresponds to the *derivative* of a quintic position profile,
    ensuring continuous and smooth acceleration with zero initial/final jerk.

    INPUTS
    -------
    final_pos : list [q1, q2]
        Desired displacement (Δq) for each joint — the total position change to achieve.
    t_step : float
        Time step between samples (in seconds).
    return_time : float, optional (default=3)
        Duration of the motion in seconds.

    OUTPUTS
    --------
    trajectory : np.ndarray
        Nx2 array, where each column represents the desired *velocity* profile
        for joint 1 and joint 2 respectively.
    """
    # Create normalized time array [0 → 1] over the motion duration
    time_array_norm = np.linspace(0, 1, int((1 / t_step) * return_time))
    
    # Compute the nominal velocity scale for each joint (Δq / total time)
    q1_dot = final_pos[0] / return_time
    q2_dot = final_pos[1] / return_time

    # Coefficients for normalized velocity polynomial:
    # v(t) = 30t^2 - 60t^3 + 30t^4
    coefficients = [0, 0, 30, -60, 30]

    # Evaluate the velocity trajectory for both joints
    q1_des = desired(coefficients, time_array_norm, q1_dot)
    q2_des = desired(coefficients, time_array_norm, q2_dot)
    
    # Combine both joint velocities into a single array
    trajectory = np.column_stack((q1_des, q2_des))
    return trajectory



def ee_vel_trajectory(starting_pos, final_pos, current_pos, t_step, return_time=3):
    """
    Generates a *two-phase end-effector velocity trajectory* for a planar manipulator,
    using smooth quintic velocity profiles for each phase:

        1. Move from current position → start position
        2. Move from start position → final position

    Each phase ensures zero velocity and acceleration at its boundaries,
    producing continuous, physically realistic motion suitable for 
    kinematic control or joint-space interpolation.

    INPUTS
    -------
    starting_pos : list [q1, q2]
        Desired joint configuration for the start of the trajectory.
    final_pos : list [q1, q2]
        Desired joint configuration for the end of the trajectory.
    current_pos : list [q1, q2]
        Current measured joint configuration.
    t_step : float
        Time step between samples (in seconds).
    return_time : float, optional (default=3)
        Duration of each motion phase (current→start and start→final).

    OUTPUTS
    --------
    trajectory : np.ndarray
        Combined Nx2 array containing the full joint velocity trajectory
        for both motion segments.
    """

    # --- Phase 1: Move from current position → start position ---
    # Compute joint displacements for this segment
    q1 = (current_pos[0] - starting_pos[0])
    q2 = (current_pos[1] - starting_pos[1])
    q = [q1, q2]

    # Generate velocity profile for this displacement
    trajectory_current_to_start = vel_trajectory(q, t_step, return_time)

    # --- Phase 2: Move from start position → final position ---
    # Compute joint displacements for this segment
    q1 = (starting_pos[0] - final_pos[0])
    q2 = (starting_pos[1] - final_pos[1])
    q = [q1, q2]

    # Generate velocity profile for this displacement
    trajectory_start_to_end = vel_trajectory(q, t_step, return_time)

    # --- Combine both motion phases into a continuous trajectory ---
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
