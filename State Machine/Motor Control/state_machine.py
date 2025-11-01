# Import status classes and state state actions
from status import States, Status
import state_action as sa



# Define state machine class
class StateMachine(object):
    
    # Initialize class object
    def __init__(self):
        
        # Create status object
        self.status = Status()

        # Store all states in dictionary state_action and couple the states to the respective state action class (waiting, reading or moving)
        self.state_action = {
            States.HOME: sa.Home(self.status),
            States.CALIBRATING: sa.Calibrating(self.status),
            States.MOVING: sa.Moving(self.status),
            States.WATERING: sa.Watering(self.status)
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
    

    
