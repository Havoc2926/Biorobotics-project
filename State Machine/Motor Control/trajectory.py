import ulab
from ulab import numpy as np


def home_trajectory(current_pos, final_pos, t_step, return_time=3):
    """
    Generate a smooth *position trajectory* that moves each joint 
    from its current position to a specified home/final position.

    The motion follows a quintic (5th-order) polynomial profile based 
    on normalized time τ ∈ [0, 1], ensuring:
        - Zero initial/final velocity
        - Zero initial/final acceleration
        → i.e., smooth, minimum-jerk motion

    Parameters
    ----------
    current_pos : list [q1, q2]
        Current encoder positions for both joints.
    final_pos : list [q1, q2], optional
        Target/home position for both joints. Default = [0, 0].
    t_step : float
        Sampling time step (in seconds).
    return_time : float, optional
        Total duration of the motion (seconds). Default = 3.

    Returns
    -------
    trajectory : np.ndarray
        Nx2 array of desired *joint positions*.
        Each column corresponds to one joint.
    """
    # Quintic polynomial coefficients for smooth position profile:
    # q(τ) = 10τ³ - 15τ⁴ + 6τ⁵
    coefficients = [0, 0, 10, -15, 6]

    # Generate desired joint trajectories using the base polynomial
    q1_des = desired(coeffs=coefficients, t_step=t_step, t_return=return_time, start=start_pos[0], finish=final_pos[0])
    q2_des = desired(coeffs=coefficients, t_step=t_step, t_return=return_time, start=start_pos[1], finish=final_pos[1])

    # Combine both joint trajectories into one 2D array
    trajectory = np.column_stack((q1_des, q2_des))
    return trajectory



def vel_trajectory(start_pos, final_pos, t_step, return_time=3):
    """
    Generate a smooth *velocity trajectory* between start and final joint positions.

    The trajectory is the first derivative (with respect to time) 
    of a quintic position polynomial. It ensures continuous velocity 
    and acceleration with zero initial/final jerk.

    Parameters
    ----------
    start_pos : list [q1, q2]
        Starting joint positions.
    final_pos : list [q1, q2]
        Target joint positions.
    t_step : float
        Sampling time step (in seconds).
    return_time : float, optional
        Total duration of the motion (seconds). Default = 3.

    Returns
    -------
    trajectory : np.ndarray
        Nx2 array of desired *joint velocities*.
        Each column corresponds to one joint.
    """
    # Normalized-time velocity coefficients:
    # v(τ) = -30τ² + 60τ³ - 30τ⁴
    coefficients = [0, 30, -60, 30]

    # Generate desired velocity trajectories for both joints
    q1_des = desired(coeffs=coefficients, dot_order=1, t_step=t_step, t_return=return_time, start=start_pos[0], finish=final_pos[0])
    q2_des = desired(coeffs=coefficients, dot_order=1, t_step=t_step, t_return=return_time, start=start_pos[1], finish=final_pos[1])

    # Combine both joint velocity trajectories
    trajectory = np.column_stack((q1_des, q2_des))
    return trajectory



def ee_vel_trajectory(starting_pos, final_pos, current_pos, t_step, return_time=3):
    """
    Generate a *two-phase end-effector velocity trajectory* for a planar manipulator.

    The trajectory consists of:
        Phase 1: Move from current → start position
        Phase 2: Move from start → final position

    Both phases follow smooth quintic velocity profiles ensuring:
        - Continuous velocity and acceleration
        - Zero velocity at start/end of each segment

    Parameters
    ----------
    starting_pos : list [q1, q2]
        Desired start configuration for the motion.
    final_pos : list [q1, q2]
        Desired end configuration.
    current_pos : list [q1, q2]
        Current measured joint positions.
    t_step : float
        Sampling time step (seconds).
    return_time : float, optional
        Duration of each motion phase. Default = 3 seconds.

    Returns
    -------
    trajectory : np.ndarray
        Combined Nx2 velocity trajectory for both motion phases.
        Columns correspond to joint 1 and joint 2.
    """
    # --- Phase 1: current → start ---
    trajectory_current_to_start = vel_trajectory(current_pos, starting_pos, t_step, return_time)

    # --- Phase 2: start → final ---
    trajectory_start_to_end = vel_trajectory(starting_pos, final_pos, t_step, return_time)

    # Combine both motion segments vertically (stacked in time)
    trajectory = np.vstack((trajectory_current_to_start, trajectory_start_to_end))
    return trajectory



def desired(coeffs, dot_order, t_step, t_return, start, finish=0.0):
    """
    Evaluate a scaled polynomial (and its time derivatives) over normalized time τ = t / t_return.

    Given polynomial coefficients `coeffs = [c0, c1, ..., cn-1]` for normalized time τ,
    this function computes the position, velocity, or acceleration trajectory depending
    on `dot_order`.

    Polynomial form:
        P(τ) = c0*τ + c1*τ² + c2*τ³ + ... + cn-1*τⁿ

    Time derivatives are computed via:
        dⁿP/dtⁿ = (1 / t_return)ⁿ * dⁿP/dτⁿ

    Parameters
    ----------
    coeffs : list
        Polynomial coefficients in ascending power order.
    dot_order : int
        Derivative order (0=position, 1=velocity, 2=acceleration, ...).
    t_step : float
        Sampling step size (seconds).
    t_return : float
        Total duration of the trajectory (seconds).
    start : float
        Starting value (used only for position).
    finish : float
        Final value (target state).

    Returns
    -------
    desired_output : np.ndarray
        Evaluated trajectory (position, velocity, or acceleration) over normalized time.
        output = start + (final - start)*P(τ)
    """
    # Normalized time array τ ∈ [0, 1]
    tau = np.linspace(0, 1, int((1 / t_step) * t_return))

    # Evaluate polynomial or its derivative in normalized time
    desired = sum(coeffs[i] * (np.array(tau) ** (i+1)) for i in range(len(coeffs)))

    # Apply scaling and offset for derivative order
    desired_output = (start if dot_order == 0 else 0) + (1/t_return)**dot_order * (finish - start) * desired
    return desired_output
