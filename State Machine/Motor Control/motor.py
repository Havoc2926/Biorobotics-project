# Import modules
from biorobotics import PWM
from pyb import Pin

# Motor class
class Motor(object):
    # Initialize motor starting parameters
    def __init__(self,pin_direction,pin_pwm,pwm_frequency):
        
        self.pin_direction = pin_direction          # Direction pin name    (string)
        self.pin_pwm = pin_pwm                      # PWM pin name          (string)
        self.pwm_frequency = pwm_frequency          # State machine frequency (100Hz)

        self.pwm = PWM(pin_pwm,pwm_frequency)       # Initialize PWM object as self.pwm
        self.pwm.write(0.0)                         # Beginning value is 0% PWM

        self.direction = Pin(pin_direction, Pin.OUT) # Initialize direction pin
        return
    
    # Step function, called in state_action.py -> class Moving()
    def step(self,direction,duty_cycle):
        
        #self.pin_direction = direction              # direction as given by controller
        self.duty_cycle = duty_cycle                # duty cycle as given by controller

        self.pwm.write(duty_cycle)                  # Write duty cycle pwm to the pwm object (motor)
        self.direction.value(direction)             # Write direction value to the direction pin
        return