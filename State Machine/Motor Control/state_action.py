# Import modules/classes
from status import States, Status
from biorobotics import PWM
from biorobotics import AnalogIn
from biorobotics import SerialPC
from machine import Pin
from pyb import LED


# Template state action class. (technically not necessary since all classes redefine the functions, but nice to keep the base nonetheless)
class StateActionBase(object):
    """
    Template class for all state action classes
    """

    def __init__(self, status):
        self.status = status
        return
    
    def guard(self):
        return False
    
    def entry(self):
        return
    
    def run(self):
        return
    
    def exit(self):
        return
    

# Waiting actions:
class Waiting(StateActionBase):
    # Initialize
    def __init__(self, status):
        super().__init__(status)                # Init function is the same as init function of base class (StateActionBase)
        return
    
    # Entry Action
    def entry(self):
        self.status.leds[0].on()                # Green LED on
        return
    
    # Run action
    def run(self):
        # PWM = 0
        self.status.motor.step(0,0)             # Set motor PWM and direction to 0 
        return
    
    # Guard action
    def guard(self):
        return (self.status.current_state == States.MOVING and
                 self.status.button_state)      # Check whether button is pressed and the current state is MOVING, if yes: switch to WAITING (state_machine.py: for loop in step function)
    
    # Exit action
    def exit(self):
        self.status.leds[0].off()               # Green LED off
        return
    

# Reading actions:
class Reading(StateActionBase):
    # Initialize
    def __init__(self, status):
        super().__init__(status)                # Init function is the same as init function of base class (StateActionBase)
        return

    # Entry action
    def entry(self):
        self.status.leds[1].on()                # Yellow LED on        
        return
    
    # Run action
    def run(self):
        
        self.status.motor.step(0,0)             # Set motor PWM and direction to 0
        encoder_turns = (self.status.encoder.counter() / 64 / 131.25)

        # print(self.status.potmeter_state)       # Print potmeter state/value to terminal

        # Print potmeter state/value to serial (PuTTy or Tera Term)
        gstring = (f"State: Reading  |   Desired value: {self.status.potmeter_state:.4f}  |  Real value: {encoder_turns:.4f}")
        print(gstring)

        # Plot Desired value | Real value | Error in uscope
        self.status.serial.set(0,self.status.potmeter_state)
        self.status.serial.set(1,encoder_turns)
        self.status.serial.set(2,self.status.potmeter_state - encoder_turns)
        self.status.serial.send()





        return
    
    # Guard action
    def guard(self):
        return (self.status.current_state == States.WAITING and
                 self.status.button_state)      # Check whether button is pressed and the current state is WAITING, if yes: switch to READING (state_machine.py: for loop in step function)
    
    # Exit action
    def exit(self):
        self.status.leds[1].off()               # Green LED off
        return
    

# Moving actions:
class Moving(StateActionBase):
    # Initialize
    def __init__(self, status):
        super().__init__(status)
        return
    
    # Entry action
    def entry(self):
        self.status.leds[2].on()                # Red LED on
        return

    # Run action
    def run(self):

        encoder_turns = (self.status.encoder.counter() / 64 / 131.25)
        error = self.status.potmeter_state - encoder_turns


        # Obtain motor direction and motor PWM from controller output. Controller input is the state/value of the potmeter
        self.motor_direction, self.motor_pwm = self.status.controller.step(error)

        # Print PWM to serial (PuTTy or Tera Term)
        gstring = (f"State: Moving  |   Input PWM: {self.motor_pwm:.4f} |   Controller error: {error:.4f}   |   Desired value: {self.status.potmeter_state:.4f}  |  Real value: {encoder_turns:.4f}")
        print(gstring)
       
        
        # Set the motor direction and motor PWM to controller output
        self.status.motor.step(self.motor_direction,self.motor_pwm)

        # Plot Desired value | Real value | Error in uscope
        self.status.serial.set(0,self.status.potmeter_state)
        self.status.serial.set(1,encoder_turns)
        self.status.serial.set(2,self.status.potmeter_state - encoder_turns)
        self.status.serial.send()

        return
    
    # Guard action
    def guard(self):
        return (self.status.current_state == States.READING and 
                self.status.button_state)       # Check whether button is pressed and the current state is READING, if yes: switch to MOVING (state_machine.py: for loop in step function)
    
    def exit(self):
        self.status.leds[2].off()               # Red LED off