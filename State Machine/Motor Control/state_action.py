# Import modules/classes
from status import States, Status
from biorobotics import PWM
from biorobotics import AnalogIn
from biorobotics import SerialPC
from machine import Pin
from pyb import LED
from trajectory import home_trajectory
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
        self.pump_times_1 = [] #list to store pump intervals
        self.last_pump_time_1 = 0
        self.calibration_started = False
        self.mean_dt_1 = 0
        self.pump_times_2 = [] #list to store pump intervals
        self.last_pump_time_2 = 0
        self.mean_dt_2 = 0
        return

    # Entry action
    def entry(self):
        self.status.leds[1].on()  # Yellow LED on
        print("Entering READING state — ready for EMG calibration.")
        self.calibration_started = True
        self.pump_times_1 = []
        self.last_pump_time_1 = 0
        self.pump_times_2 = []
        self.last_pump_time_2 = 0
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
        print("pump times 1: ", self.pump_times_1)
        print("pump times 2: ", self.pump_times_2)

        if self.status.maxEnveloppe_1 > 0.04:
            if isRisingEdge(self.status.emg_1_state, 0.4):
                if self.last_pump_time_1 == 0:
                    self.last_pump_time_1 = current_time

                else:

                    dt = current_time - self.last_pump_time_1
                    self.last_pump_time_1 = current_time

                    if 0.2 < dt < 3.0:
                        self.pump_times_1.append(dt)

        if len(self.pump_times_1) >= 5:
            self.mean_dt_1 = np.mean(self.pump_times_1)
            self.status.double_pump_min_1 = 0.5 * self.mean_dt_1
            self.status.double_pump_max_1 = 1.5 * self.mean_dt_1

            print(f"Calibration complete. Median pump interval: {self.mean_dt_1:.2f}s")
            self.calibration_started = False

        if self.status.maxEnveloppe_2 > 0.04:
            if isRisingEdge(self.status.emg_2_state, 0.4):
                if self.last_pump_time_2 == 0:
                    self.last_pump_time_2 = current_time

                else:

                    dt = current_time - self.last_pump_time_2
                    self.last_pump_time_2 = current_time

                    if 0.2 < dt < 3.0:
                        self.pump_times_2.append(dt)

        if len(self.pump_times_2) >= 5:
            self.mean_dt_2 = np.mean(self.pump_times_2)
            self.status.double_pump_min_2 = 0.5 * self.mean_dt_2
            self.status.double_pump_max_2 = 1.5 * self.mean_dt_2

            print(f"Calibration complete. Median pump interval: {self.mean_dt_2:.2f}s")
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
        self.direction_1 = 1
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
        self.double_pump_time_elapsed_1 = 0
        self.double_pump_time_elapsed_2 = 0
        return



    def entry(self):
        print("ENTRY-------------------------------------------------------------------------------------------------------------------------")
        self.status.leds[2].on()  # Red LED on

        # offsets for EMG signals to ignore baseline noise
        self.offset_1 = self.status.emg_1_state
        self.offset_2 = self.status.emg_2_state

        self.direction_1 = 1
        self.direction_2 = 1
        self.trajectory_1 = 0
        self.trajectory_2 = 0
        self.double_pump_time_elapsed_1 = time.time()
        self.double_pump_time_elapsed_2 = time.time()

        return

    def run(self):

        encoder_turns_1 = (self.status.encoder_1.counter() / 64 / 131.25)
        encoder_turns_2 = ((self.status.encoder_2.counter() / 64 / 131.25) + 0.6465)
        print(f"direction 1: {self.direction_1}")

        now = time.time()

        # --- CONFIGURABLE PARAMETERS ---
        hysteresis_on = 0.3
        hysteresis_off = 0.2
        refractory_time = 0.4  # ignore retriggers < 400 ms
        direction_cooldown = 5.0  # min seconds after a direction switch
        min_gap = getattr(self.status, "double_pump_min_1", 0.3)
        max_gap = getattr(self.status, "double_pump_max_1", 1.0)

        # Track low-state between pulses
        if not hasattr(self, "emg1_active"):
            self.emg1_active = False
            self.emg2_active = False
            self.first_pump_pending_1 = False
            self.first_pump_pending_2 = False
            self.first_pump_time_1 = 0
            self.first_pump_time_2 = 0
            self.refractory_1 = 0
            self.refractory_2 = 0

        # ---------------- EMG 1 ----------------
        if now - self.refractory_1 > refractory_time:  # outside refractory
            env1 = self.status.emg_1_state
            if not self.emg1_active and env1 > hysteresis_on:
                self.emg1_active = True
                self.refractory_1 = now
                print(f"EMG1 rising edge at {now:.2f}")

                # Double-pump logic
                if now - self.double_pump_time_elapsed_1 > direction_cooldown:
                    if self.first_pump_pending_1:
                        dt = now - self.first_pump_time_1
                        if min_gap < dt < max_gap:
                            print("Double pump detected on EMG1!")
                            self.direction_1 *= -1
                            self.double_pump_time_elapsed_1 = now
                            self.first_pump_pending_1 = False
                        else:
                            # Too late → treat as single activation
                            self.first_pump_pending_1 = False
                    else:
                        # Start waiting window
                        self.first_pump_pending_1 = True
                        self.first_pump_time_1 = now
            elif self.emg1_active and env1 < hysteresis_off:
                self.emg1_active = False

        # Timeout of first-pump pending state
        if self.first_pump_pending_1 and (now - self.first_pump_time_1 > max_gap):
            # interpret as normal single movement
            self.first_pump_pending_1 = False

        # ---------------- EMG 2 ----------------
        if now - self.refractory_2 > refractory_time:
            env2 = self.status.emg_2_state
            if not self.emg2_active and env2 > hysteresis_on:
                self.emg2_active = True
                self.refractory_2 = now
                print(f"EMG2 rising edge at {now:.2f}")

                if now - self.double_pump_time_elapsed_2 > direction_cooldown:
                    if self.first_pump_pending_2:
                        dt = now - self.first_pump_time_2
                        if min_gap < dt < max_gap:
                            print("Double pump detected on EMG2!")
                            self.direction_2 *= -1
                            self.double_pump_time_elapsed_2 = now
                            self.first_pump_pending_2 = False
                        else:
                            self.first_pump_pending_2 = False
                    else:
                        self.first_pump_pending_2 = True
                        self.first_pump_time_2 = now
            elif self.emg2_active and env2 < hysteresis_off:
                self.emg2_active = False

        if self.first_pump_pending_2 and (now - self.first_pump_time_2 > max_gap):
            self.first_pump_pending_2 = False

        # --- Movement logic (unchanged) ---
        if self.status.emg_1_state > 0.3:
            self.trajectory_1 = (self.status.emg_1_state - self.offset_1) * self.direction_1
        else:
            self.trajectory_1 = 0

        if self.status.emg_2_state > 0.3:
            self.trajectory_2 = (self.status.emg_2_state - self.offset_2) * self.direction_2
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
        self.status.serial.set(0, self.direction_1) #change
        self.status.serial.set(1, self.trajectory_1)
        self.status.serial.set(2, self.trajectory_error_1)
        self.status.serial.set(3, self.direction_2)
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
        direction_1, pwm_1 = self.status.velocity_controller_1.step(self.trajectory_error_1)
        direction_2, pwm_2 = self.status.velocity_controller_2.step(self.trajectory_error_2)

        #Flipping the direction of motor 2 to match motor control conventions.
        direction_2 = 1 - direction_2
        direction_1 = direction_1

        #Steps the motors with the calculated directions and PWM values.
        self.status.motor_1.step(direction_1, pwm_1)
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
