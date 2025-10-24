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
        super().__init__(status)  # Init function is the same as init function of base class (StateActionBase)
        return

    # Entry Action
    def entry(self):
        self.status.leds[0].on()  # Green LED on
        return

    # Run action
    def run(self):
        # PWM = 0
        self.status.motor_1.step(0, 0)  # Set motor PWM and direction to 0
        self.status.motor_2.step(0, 0)  # Set motor PWM and direction to 0
        return

    # Guard action
    def guard(self):
        return (self.status.current_state == States.MOVING and
                self.status.button_state)  # Check whether button is pressed and the current state is MOVING, if yes: switch to WAITING (state_machine.py: for loop in step function)

    # Exit action
    def exit(self):
        self.status.leds[0].off()  # Green LED off
        return


# Reading actions:
class Reading(StateActionBase):
    # Initialize
    def __init__(self, status):
        super().__init__(status)  # Init function is the same as init function of base class (StateActionBase)
        return

    # Entry action
    def entry(self):
        self.status.leds[1].on()  # Yellow LED on
        return

    # Run action
    def run(self):
        self.status.motor_1.step(0, 0)  # Set motor PWM and direction to 0
        encoder_turns_1 = (self.status.encoder_1.counter() / 64 / 131.25)

        self.status.motor_2.step(0, 0)
        encoder_turns_2 = (self.status.encoder_2.counter() / 64 / 131.25)

        # print(self.status.potmeter_state)       # Print potmeter state/value to terminal

        # Print potmeter state/value to serial (PuTTy or Tera Term)
        gstring = (
            f"State: Reading  |   Desired value 1: {self.status.emg_1_state:.4f}  |  Real value 1: {encoder_turns_1:.4f}")
        fstring = (
            f"State: Reading  |   Desired value 2: {self.status.emg_2_state:.4f}  |  Real value 2: {encoder_turns_2:.4f}")
        print(gstring)
        print(fstring)

        # # Plot Desired value | Real value | Error in uscope
        # self.status.serial.set(0,self.status.emg_1_state)
        # self.status.serial.set(1,encoder_turns_1)
        # self.status.serial.set(2,self.status.emg_1_state - encoder_turns_1)
        #
        # self.status.serial.set(3, self.status.emg_2_state)
        # self.status.serial.set(4, encoder_turns_2)
        # self.status.serial.set(5, self.status.emg_2_state - encoder_turns_2)

        self.status.serial.set(0, self.status.emg_1.read())
        self.status.serial.set(1, self.status.emg_2.read())

        self.status.serial.send()

        return

    # Guard action
    def guard(self):
        return (self.status.current_state == States.WAITING and
                self.status.button_state)  # Check whether button is pressed and the current state is WAITING, if yes: switch to READING (state_machine.py: for loop in step function)

    # Exit action
    def exit(self):
        self.status.leds[1].off()  # Green LED off
        return


# Moving actions:
class Moving(StateActionBase):
    # Initialize
    def __init__(self, status):
        super().__init__(status)
        return

    # Entry action
    def entry(self):
        self.status.leds[2].on()  # Red LED on
        return

    # Run action
    def run(self):
        encoder_turns_1 = (self.status.encoder_1.counter() / 64 / 131.25)
        if self.status.emg_1_state > 0.5:
            self.status.emg_1_state = 1
        error_1 = (2 * self.status.emg_1_state) -  encoder_turns_1
        #print(f"Encoder turns 1: {encoder_turns_1:.4f}, Error 1: {error_1:.4f}")

        encoder_turns_2 = (self.status.encoder_2.counter() / 64 / 131.25)
        if self.status.emg_2_state > 0.5:
            self.status.emg_2_state = 1
        error_2 = (2 * self.status.emg_2_state) -  encoder_turns_2

        # Obtain motor direction and motor PWM from controller output. Controller input is the state/value of the potmeter
        self.motor_direction_1, self.motor_pwm_1 = self.status.controller_1.step(error_1)
        print(f"direction motor: {self.status.motor_1.direction.value()}")
        print(f"Controller 1 output - Direction: {self.motor_direction_1}, PWM: {self.motor_pwm_1}, Control sgnal: {self.status.controller_1.control_signal:.4f}")
        self.motor_direction_2, self.motor_pwm_2 = self.status.controller_2.step(error_2)
        print(f"direction motor: {self.status.motor_2.direction.value()}")
        print(
            f"Controller 2 output - Direction: {self.motor_direction_2}, PWM: {self.motor_pwm_2}, Control sgnal: {self.status.controller_2.control_signal:.4f}")
        if self.motor_direction_1 == 0:
            self.motor_direction_1 = 1
        else:
            self.motor_direction_1 = 0

        # Print PWM to serial (PuTTy or Tera Term)
        gstring = (
            f"State: Moving  |   Input PWM 1: {self.motor_pwm_1:.4f} |   Controller error 1: {error_1:.4f}   |   Desired value 1: {self.status.emg_1_state:.4f}  |  Real value 1: {encoder_turns_1:.4f}")
        fstring = (
            f"State: Moving  |   Input PWM 2: {self.motor_pwm_2:.4f} |   Controller error 2: {error_2:.4f}   |   Desired value 2: {self.status.emg_2_state:.4f}  |  Real value 2: {encoder_turns_2:.4f}")
        print(gstring)
        print(fstring)

        # Set the motor direction and motor PWM to controller output

        if encoder_turns_1 < 2.3:
            self.status.motor_1.step(self.motor_direction_1, self.motor_pwm_1)
        elif encoder_turns_1 >= 2.3 and self.motor_direction_1 == 0:
            self.status.motor_1.step(self.motor_direction_1, self.motor_pwm_1)
        # elif encoder_turns_1 <= -1 and self.motor_direction_1 == 1:
        #     self.status.motor_1.step(self.motor_direction_1, self.motor_pwm_1)

        if encoder_turns_2 < 2.3:
            self.status.motor_2.step(self.motor_direction_2, self.motor_pwm_2)
        elif encoder_turns_2 >= 2.3 and self.motor_direction_2 == 0:
            self.status.motor_2.step(self.motor_direction_2, self.motor_pwm_2)

        # Plot Desired value | Real value | Error in uscope
        self.status.serial.set(0, self.status.emg_1_state)
        self.status.serial.set(1, encoder_turns_1)
        self.status.serial.set(2, self.status.emg_1_state - encoder_turns_1)

        self.status.serial.set(3, self.status.emg_2_state)
        self.status.serial.set(4, encoder_turns_2)
        self.status.serial.set(5, self.status.emg_2_state - encoder_turns_2)

        self.status.serial.send()

        return

    # Guard action
    def guard(self):
        return (self.status.current_state == States.READING and
                self.status.button_state)  # Check whether button is pressed and the current state is READING, if yes: switch to MOVING (state_machine.py: for loop in step function)

    def exit(self):
        self.status.leds[2].off()  # Red LED off
