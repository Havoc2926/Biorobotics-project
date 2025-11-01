# Import modules/classes
from status import States, Status
from biorobotics import PWM
from biorobotics import AnalogIn
from biorobotics import SerialPC
from machine import Pin
from pyb import LED
from trajectory import home_trajectory, vel_trajectory, ee_vel_trajectory
import time
import ulab
from ulab import numpy as np
from kinematics import *


class StateActionBase(object):
    """
    Template class for all state action classes
    """

    def __init__(self, status):
        self.status = status
        return

    def guard(self): #A guard is the condition that is checked before transitioning to the state.
        return False

    def entry(self):
        return

    def run(self):
        return

    def exit(self):
        return




class Home(StateActionBase):
    # Initializes the trajectory and counter variables used to track the homing process.
    def __init__(self, status):
        super().__init__(status)
        self.counter = 0
        self.trajectory = np.zeros((2,2))
        self.startTime = time.time()
        return

    def entry(self):
        self.status.leds[0].on()  # Green LED on

        encoder_turns_1 = (self.status.encoder_1.counter() / 64 / 131.25)
        encoder_turns_2 = (self.status.encoder_2.counter() / 64 / 131.25) + self.status.motor_2_offset #Calculates the current position of the second encoder, adjusting for an offset owing to the maximum allowed retraction of the prismatic joint

        encoder_positions = [encoder_turns_1, encoder_turns_2]
        self.trajectory = home_trajectory(current_pos=encoder_positions, t_step=self.status.t_step) #Calculates a trajectory to return to the home position

        return

    def run(self):

        encoder_turns_1 = (self.status.encoder_1.counter() / 64 / 131.25)
        encoder_turns_2 = (self.status.encoder_2.counter() / 64 / 131.25) + 0.6465

        print(f"encoder count 1: {encoder_turns_1}, encoder count 2: {encoder_turns_2}")

        if not (abs(encoder_turns_1) < 0.01 and 0.01 + 0.6465 > abs(encoder_turns_2) > 0.6465 - 0.01): #Checks if both joints are within a small threshold of the home position
            if self.counter < len(self.trajectory) - 1:

                #Calculates the position error for both joints based on the desired trajectory.
                error_1 = self.trajectory[self.counter, 0] - encoder_turns_1
                error_2 = (self.trajectory[self.counter, 1] + 0.6465) - encoder_turns_2

                #Computes the motor direction and pwm using the position errors.
                direction_1, pwm_1 = self.status.position_controller_1.step(error_1)
                direction_2, pwm_2 = self.status.position_controller_2.step(error_2)

                #flips the direction of motor 2.
                direction_2 = 1- direction_2

                #Steps the motor with the calculated direction and pwm.
                self.status.motor_1.step(direction_1, pwm_1)
                self.status.motor_2.step(direction_2, pwm_2)
                self.counter += 1

            else: #Once the trajectory is complete, it fine-tunes the position to ensure it reaches the exact home position.

                error_1 = 0 - encoder_turns_1
                error_2 = 0.6465 - encoder_turns_2

                direction_1, pwm_1 = self.status.position_controller_1.step(error_1)
                direction_2, pwm_2 = self.status.position_controller_2.step(error_2)

                direction_2 = 1- direction_2

                self.status.motor_1.step(direction_1, pwm_1)
                self.status.motor_2.step(direction_2, pwm_2)

        else:
            #If home, stop motors.
            self.status.motor_1.step(0, 0)
            self.status.motor_2.step(0, 0)

        return


    def guard(self):
        return ((self.status.current_state == States.MOVING) and
                self.status.button_state)  # Check whether button is pressed and the current state is MOVING, if yes: switch to Home

    # Exit action
    def exit(self):
        self.status.leds[0].off()  # Green LED off
        self.counter = 0
        return


class Calibrating(StateActionBase):

    def __init__(self, status):
        super().__init__(status)
        self.pump_times = [] #list to store pump intervals
        self.last_pump_time = 0
        self.calibration_started = False
        self.median_dt = 0
        return

    # Entry action
    def entry(self):
        self.status.leds[1].on()  # Yellow LED on
        print("Entering READING state — ready for EMG calibration.")
        self.calibration_started = True
        self.pump_times = []
        self.last_pump_time = 0
        return

    # Run action
    def run(self):
        self.status.motor_1.step(0, 0) #Ensures motors are stopped during calibration phase
        self.status.motor_2.step(0, 0)

        encoder_turns_1 = (self.status.encoder_1.counter() / 64 / 131.25)
        encoder_turns_2 = (self.status.encoder_2.counter() / 64 / 131.25) + 0.6465

        gstring = (
            f"State: Reading  |   Desired value 1: {self.status.emg_1_state:.4f}  |  Real value 1: {encoder_turns_1:.4f}")
        fstring = (
            f"State: Reading  |   Desired value 2: {self.status.emg_2_state:.4f}  |  Real value 2: {encoder_turns_2:.4f}")
        print(gstring)
        print(fstring)

        self.status.serial.set(0, 0)
        self.status.serial.set(1, 0)
        self.status.serial.set(2, 0)

        #Measure and print the max enveloppe values for each EMG channel to check calibration.
        self.status.maxEnveloppe_1 = max(self.status.maxEnveloppe_1, self.status.enveloppe_1)
        print(f"max enveloppe 1: {self.status.maxEnveloppe_1}")

        self.status.maxEnveloppe_2 = max(self.status.maxEnveloppe_2, self.status.enveloppe_2)
        print(f"max enveloppe 2: {self.status.maxEnveloppe_2}")

        self.status.maxEnveloppe_3 = max(self.status.maxEnveloppe_3, self.status.enveloppe_3)
        print(f"max enveloppe 3: {self.status.maxEnveloppe_3}")

        current_time = time.time()

        if self.status.maxEnveloppe_1 > 0.04:
            if isRisingEdge(self.status.emg_1_state, 0.4):
                self.status.serial.set(2, 1)

                if self.last_pump_time == 0:
                    self.last_pump_time = current_time

                    print("pump detected!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!")
                    #self.status.logger.log("Pump detected!")
                else:
                    self.status.serial.set(3, 1)

                    dt = current_time - self.last_pump_time
                    self.last_pump_time = current_time
                    #self.status.logger.log(f"Pump detected at {current_time:.2f}s, interval since last: {dt:.2f}s")
                    # Only count intervals that are reasonable (0.2–2 s)
                    if 0.2 < dt < 3.0:
                        self.pump_times.append(dt)
                        print(f"Pump interval recorded: {dt:.2f}s!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!")
                        self.status.serial.set(2, 1)

                        #self.status.logger.log(f"Pump interval recorded: {dt:.2f}s")

                        # After collecting enough samples, calculate adaptive timing
        if len(self.pump_times) >= 5:  # can be 5–10 depending on calibration
            self.median_dt = np.mean(self.pump_times)
            # store adaptive limits in status for use in Moving.run()
            self.status.double_pump_min = 0.5 * self.median_dt
            self.status.double_pump_max = 1.5 * self.median_dt
            #print(f"Adaptive double-pump timing calibrated! Median: {self.median_dt:.2f}s, Range: {self.status.double_pump_min:.2f}-{self.status.double_pump_max:.2f}s")
            self.status.serial.set(4, self.median_dt)

            #self.status.logger.log(f"Pump detected at {current_time:.2f}s, interval since last: {dt:.2f}s")
            self.calibration_started = False

        self.status.serial.send()

        return

    # Guard action
    def guard(self):
        return (self.status.current_state == States.HOME and
                self.status.button_state)  # Check whether button is pressed and the current state is WAITING, if yes: switch to READING (state_machine.py: for loop in step function)

    # Exit action
    def exit(self):
        self.status.leds[1].off()  # Green LED off
        return


class Moving(StateActionBase):
    # Initializes variables for motor directions, trajectory tracking, and encoder velocities.
    def __init__(self, status):
        super().__init__(status)
        self.direction_1 = 0
        self.last_pulse_time_1 = 0
        self.direction_2 = 1
        self.last_pulse_time_2 = 0
        self.trajectory_error_1 = 0
        self.trajectory_error_2 = 0
        self.trajectory = np.zeros((2,2))
        self.trajectory_1 = np.zeros(2)
        self.trajectory_2 = np.zeros(2)
        self.prev_enc_1 = 0
        self.prev_enc_2 = 0.6465
        self.encoder_vel_1 = 0
        self.encoder_vel_2 = 0
        return



    def entry(self):
        print("ENTRY-------------------------------------------------------------------------------------------------------------------------")
        self.status.leds[2].on()  # Red LED on

        # offsets for EMG signals to ignore baseline noise
        self.offset_1 = self.status.emg_1_state
        self.offset_2 = self.status.emg_2_state

        self.direction_1 = 0
        self.trajectory_1 = 0
        self.trajectory_2 = 0

        return

    def run(self):

        encoder_turns_1 = (self.status.encoder_1.counter() / 64 / 131.25)
        encoder_turns_2 = ((self.status.encoder_2.counter() / 64 / 131.25) + 0.6465)

        #Ignores small EMG signals to prevent erratic and accidental movements.
        if self.status.emg_1_state > 0.3:
            self.trajectory_1 = self.status.emg_1_state - self.offset_1
        else:
            self.trajectory_1 = 0

        if self.status.emg_2_state > 0.3:
            self.trajectory_2 = self.status.emg_2_state - self.offset_2
        else:
            self.trajectory_2 = 0

        #Calculates the required joint velocities to achieve the desired end-effector velocities based on the EMG inputs.
        joint_vels = joint_velocities_from_end_velocity(encoder_turns_1, encoder_turns_2, np.array([self.trajectory_1, self.trajectory_2]))

        #Clamps the joint velocities to ensure they remain within safe operational limits.
        joint_vels[0] = np.clip(joint_vels[0], -2, 2)
        joint_vels[1] = np.clip(joint_vels[1], -2, 2)

        #Flips the sign of the joint velocities to match the motor control conventions.
        self.trajectory_1 = -joint_vels[0]
        self.trajectory_2 = -joint_vels[1]

        #Plots the desired trajectory, actual encoder velocities, and trajectory errors to serial for debugging.
        self.status.serial.set(0, self.encoder_vel_1) #change
        self.status.serial.set(1, self.trajectory_1)
        self.status.serial.set(2, self.trajectory_error_1)
        self.status.serial.set(3, self.encoder_vel_2)
        self.status.serial.set(4, self.trajectory_2)
        self.status.serial.set(5, self.trajectory_error_2)
        self.status.serial.send()

        #Calculates the actual velocities of the encoders based on the change in position over the time step.
        self.encoder_vel_1 = ((encoder_turns_1 - getattr(self, "prev_enc_1", 0)) / self.status.t_step) * (2 * np.pi)
        self.encoder_vel_2 = ((encoder_turns_2 - getattr(self, "prev_enc_2", 0)) / self.status.t_step) * (2 * np.pi * 0.025)

        self.prev_enc_1 = encoder_turns_1
        self.prev_enc_2 = encoder_turns_2

        self.trajectory_error_1 = self.trajectory_1 - self.encoder_vel_1
        self.trajectory_error_2 = self.trajectory_2 - self.encoder_vel_2

        #Calculates motor directions and PWM values using velocity controllers based on the trajectory errors.
        self.direction_1, pwm_1 = self.status.velocity_controller_1.step(self.trajectory_error_1)
        direction_2, pwm_2 = self.status.velocity_controller_2.step(self.trajectory_error_2)

        #Flipping the direction of motor 2 to match motor control conventions.
        direction_2 = 1-direction_2
        self.direction_1 = self.direction_1

        #Steps the motors with the calculated directions and PWM values.
        self.status.motor_1.step(self.direction_1, pwm_1)
        self.status.motor_2.step(direction_2, pwm_2)


        gstring = (
            f"State: Moving  |  Controller error 1: {self.trajectory_error_1:.4f}   |   Desired value 1: {self.trajectory_1:.4f}  |   Real value 1: {encoder_turns_1:.4f}")
        fstring = (
            f"State: Moving  |    Controller error 2: {self.trajectory_error_2:.4f}   |   Desired value 2: {self.trajectory_2:.4f}  |  Real value 2: {encoder_turns_2:.4f}")
        print(gstring)
        print(fstring)


        self.status.water_debounce_time = self.status.water_debounce_time + 1


    # Guard action
    def guard(self):

        self.debounce_time_passed = self.status.water_debounce_time > self.status.water_debounce_max

        #True if button pressed during calibrating state or if button pressed during watering state with debounce time passed
        return ((self.status.current_state == States.CALIBRATING and
                self.status.button_state) or  (self.status.current_state == States.WATERING and isRisingEdge(emg_value=self.status.emg_3_state, threshold=0.67) and self.debounce_time_passed))# Check whether button is pressed and the current state is READING, if yes: switch to MOVING (state_machine.py: for loop in step function)

    def exit(self):
        self.status.leds[2].off()  # Red LED off
        self.status.water_debounce_time = 0

class Watering(StateActionBase):

    """
    Class to control the delivery of water through a pump when in the WATERING state. Can only be entered from the MOVING state upon a specific EMG signal from emg 3.
    """
    def __init__(self, status):
        super().__init__(status)
        return

    def entry(self):
        print("Entering WATERING state — Activating water pump.")
        self.status.leds[0].on() # Green LED on
        self.status.leds[1].on() # Yellow LED on
        self.status.leds[2].on() # Red LED on

        self.status.valve_switch.value(0)  # Activate water pump
        self.status.button_state = 0 # Reset button state to avoid immediate re-entry

        return

    def run(self):
        self.status.water_debounce_time = self.status.water_debounce_time + 1

        self.status.motor_1.step(0, 0)
        self.status.motor_2.step(0, 0)  # Set motor PWM and direction to 0
        return

    def guard(self):
        self.debounce_time_passed = self.status.water_debounce_time > self.status.water_debounce_max

        #Check whether the current state is Moving and if there is a rising edge on emg 3 with debounce time passed
        return (self.status.current_state == States.MOVING and isRisingEdge(emg_value=self.status.emg_3_state, threshold=0.67) and self.debounce_time_passed)


    def exit(self):
        print("Exiting WATERING state — Deactivating water pump.")
        self.status.leds[1].off()  # Yellow LED off
        self.status.leds[0].off()  # Yellow LED off
        self.status.leds[2].off()  # Yellow LED off

        self.status.valve_switch.value(1)  # Deactivate water pump
        self.status.water_debounce_time = 0
        return


def isRisingEdge(emg_value, threshold =0.4): #Function to detect rising edge based on threshold
    return emg_value > threshold
def isFallingEdge(emg_value, threshold=0.2): #Function to detect falling edge based on threshold
    return emg_value < threshold
