# Import status classes and state state actions
from status import States, Status
import state_action as sa
import numpy as np


# Define state machine class
class StateMachine(object):
    
    # Initialize class object
    def __init__(self):
        
        # Create status object
        self.status = Status()

        # Store all states in dictionary state_action and couple the states to the respective state action class (waiting, reading or moving)
        self.state_action = {
            States.WAITING: sa.Waiting(self.status),
            States.READING: sa.Reading(self.status),
            States.MOVING: sa.Moving(self.status)
        }
        return
    
    
    # Step function, this is called every time step of the ticker (sm.step() in main.py)
    def step(self):
        """
        To be executed every time step
        """

        # Read from all sensors, function in status class object (as initialized in __init__())
        self.status.update_sensors()

        # Check all guards. For every state and action in the dictionary self.state_action check whether the guard is activated (so, button is pressed).
        for state, action in self.state_action.items():
            
            # If the button is pressed:
            if action.guard():
                # Perform exit action of previous state
                self.state_action[self.status.current_state].exit()

                # Perform transition to next state
                self.status.current_state = state

                # execute entry action of new state
                action.entry()

                break # Break the loop: So don't execute the run action of the new state (this tick only the entry action is ran)


        # If no guards are activated (button pressed): Excute the action of the current state
        self.state_action[self.status.current_state].run()

        return
    

    
    def jacobian(theta, L, r=(rx, ry)):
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
    
    def joint_velocities_from_end_velocity(theta, L, p_dot, r=(rx, ry)):
        """Solve q_dot = J^{-1} p_dot"""
        J = jacobian(theta, L, r)
        if np.linalg.matrix_rank(J) < 2:
            raise ValueError("Jacobian singular at this pose.")
        return np.linalg.solve(J, p_dot)