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

    @property
    def encoder_turns_1(self):
        return self.status.encoder_1.counter() / (64 * 131.25)

    @property
    def encoder_turns_2(self):
        return self.status.encoder_2.counter() / (64 * 131.25)



# Waiting actions:
class Waiting(StateActionBase):
    # Initialize
    def __init__(self, status):
        super().__init__(status)  # Init function is the same as init function of base class (StateActionBase)
        self.counter = 0
        self.trajectory = np.zeros((2,2))
        self.startTime = time.time()
        return

    # Entry Action
    def entry(self):
        self.status.leds[0].on()  # Green LED on
        encoder_turns_1 = (self.status.encoder_1.counter() / 64 / 131.25)
        encoder_turns_2 = (self.status.encoder_2.counter() / 64 / 131.25) + 0.6465

        encoder_positions = [encoder_turns_1, encoder_turns_2]
        self.trajectory = home_trajectory(current_pos=encoder_positions, t_step=self.status.t_step) #Generate trajectory from current position to home position

        encoder_positions = [self.encoder_turns_1, self.encoder_turns_2]

        self.trajectory = home_trajectory(current_pos=encoder_positions, final_pos=(0,0), t_step=self.status.t_step) #Generate trajectory from current position to home position
        return

    # Run action
    def run(self):
        # PWM = 0

        encoder_turns_1 = (self.status.encoder_1.counter() / 64 / 131.25)
        encoder_turns_2 = (self.status.encoder_2.counter() / 64 / 131.25) + 0.6465
        #
        print(f"encoder count 1: {encoder_turns_1}, encoder count 2: {encoder_turns_2}")

        if not (abs(encoder_turns_1) < 0.01 and abs(encoder_turns_2) < 0.01 + 0.6465 and abs(encoder_turns_2) > 0.6465 - 0.01):
            if self.counter < len(self.trajectory) - 1:
                error_1 = self.trajectory[self.counter, 0] - encoder_turns_1
                error_2 = (self.trajectory[self.counter, 1] + 0.6465) - encoder_turns_2

                direction_1, pwm_1 = self.status.position_controller_1.step(error_1)
                direction_2, pwm_2 = self.status.position_controller_2.step(error_2)

                direction_2 = 1- direction_2

                self.status.motor_1.step(direction_1, pwm_1)
                self.status.motor_2.step(direction_2, pwm_2)
                self.counter += 1

            else:
                error_1 = 0 - encoder_turns_1
                error_2 = 0.6465 - encoder_turns_2

                direction_1, pwm_1 = self.status.position_controller_1.step(error_1)
                direction_2, pwm_2 = self.status.position_controller_2.step(error_2)

                direction_2 = 1- direction_2

                self.status.motor_1.step(direction_1, pwm_1)
                self.status.motor_2.step(direction_2, pwm_2)

        else:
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
        self.counter = 0
        return


# Reading actions:
class Reading(StateActionBase):
    # Initialize
    def __init__(self, status):
        super().__init__(status)  # Init function is the same as init function of base class (StateActionBase)
        self.pump_times = []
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
        self.status.motor_1.step(0, 0)  # Set motor PWM and direction to 0
        self.status.motor_2.step(0, 0)
        encoder_turns_2 = (self.status.encoder_2.counter() / 64 / 131.25) + 0.6465

        gstring = (
            f"State: Reading  |   Desired value 1: {self.status.emg_1_state:.4f}  |  Real value 1: {self.encoder_turns_1:.4f}")
        fstring = (
            f"State: Reading  |   Desired value 2: {self.status.emg_2_state:.4f}  |  Real value 2: {self.encoder_turns_2:.4f}")
        print(gstring)
        print(fstring)

        self.status.serial.set(0, self.status.emg_1.read())
        self.status.serial.set(1, self.status.emg_2.read())
        self.status.serial.set(2, 0)
        self.status.serial.set(3, 0)
        self.status.serial.set(4, 0)

        self.status.serial.send()


        self.status.maxEnveloppe_1 = max(self.status.maxEnveloppe_1, self.status.enveloppe_1)
        print(f"max enveloppe 1: {self.status.maxEnveloppe_1}")

        self.status.maxEnveloppe_2 = max(self.status.maxEnveloppe_2, self.status.enveloppe_2)
        print(f"max enveloppe 2: {self.status.maxEnveloppe_2}")
        print(f"last_pump_time:{self.last_pump_time}")
        print(f"pump_times:{self.pump_times}")
        print(f"median dt:{self.median_dt}")

        # --- NEW: Adaptive timing calibration logic ---
        current_time = time.time()
        print(f"double_pump_min: {self.status.double_pump_min} | double_pump_max: {self.status.double_pump_max}")
        # Simple rising-edge detect for EMG1 (you can mirror for EMG2 if needed)
        #self.status.logger.log("Logging started.")
        if self.status.maxEnveloppe_1 > 0.04:
            if isRisingEdge(self.status.emg_1_state, 0.4):
                self.status.serial.set(2, 1)
                self.status.serial.send()
                if self.last_pump_time == 0:
                    self.last_pump_time = current_time

                    print("pump detected!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!")
                    #self.status.logger.log("Pump detected!")
                else:
                    self.status.serial.set(3, 1)
                    self.status.serial.send()
                    dt = current_time - self.last_pump_time
                    self.last_pump_time = current_time
                    #self.status.logger.log(f"Pump detected at {current_time:.2f}s, interval since last: {dt:.2f}s")
                    # Only count intervals that are reasonable (0.2–2 s)
                    if 0.2 < dt < 3.0:
                        self.pump_times.append(dt)
                        print(f"Pump interval recorded: {dt:.2f}s!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!")
                        self.status.serial.set(2, 1)
                        self.status.serial.send()
                        #self.status.logger.log(f"Pump interval recorded: {dt:.2f}s")

                        # After collecting enough samples, calculate adaptive timing
        if len(self.pump_times) >= 5:  # can be 5–10 depending on calibration
            self.median_dt = np.mean(self.pump_times)
            # store adaptive limits in status for use in Moving.run()
            self.status.double_pump_min = 0.5 * self.median_dt
            self.status.double_pump_max = 1.5 * self.median_dt
            print(f"Adaptive double-pump timing calibrated! Median: {self.median_dt:.2f}s, Range: {self.status.double_pump_min:.2f}-{self.status.double_pump_max:.2f}s")
            self.status.serial.set(4, self.median_dt)
            self.status.serial.send()
            #self.status.logger.log(f"Pump detected at {current_time:.2f}s, interval since last: {dt:.2f}s")
            self.calibration_started = False

        #Calibrate maximum enveloppe values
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
        self.direction_1 = 0
        self.last_pulse_time_1 = 0
        self.direction_2 = 1
        self.last_pulse_time_2 = 0
        self.counter = 0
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

    # Entry action
    def entry(self):
        print("ENTRY-------------------------------------------------------------------------------------------------------------------------")
        self.status.leds[2].on()  # Red LED on
        self.final_positions = [-0.25, 1]
        encoder_turns_1 = (self.status.encoder_1.counter() / 64 / 131.25)
        encoder_turns_2 = (self.status.encoder_2.counter() / 64 / 131.25) + 0.6465
        self.trajectory = ee_vel_trajectory(starting_pos=[-0.3, 0.3], final_pos=[0.3, 0.3], current_pos = [encoder_turns_1, encoder_turns_2], t_step=self.status.t_step)
        self.trajectory_1 = self.trajectory[:,0]
        self.trajectory_2 = self.trajectory[:,1]

        return

    # Run action
    def run(self):
    # Encoder position (in turns)
        encoder_turns_1 = (self.status.encoder_1.counter() / 64 / 131.25)
        encoder_turns_2 = ((self.status.encoder_2.counter() / 64 / 131.25) + 0.6465)

    #
    #     # Compute velocity (turns/s)

    #
    #
    #
    #     # --- EMG input to desired velocity mapping ---
    #
    #     max_vel = 0.5  # turns/s
    #
    #     desired_vel_1 = 0
    #     desired_vel_2 = 0
    #
    #     pwm_1 = 0
    #     pwm_2 = 0
    #
    #     if isRisingEdge(self.status.emg_1_state, 0.67):
    #         pwm_1 = 0.6
    #         dt = time.time() - self.last_pulse_time_1
    #
    #         # get adaptive limits (fallback to defaults if not calibrated)
    #         min_gap = getattr(self.status, "double_pump_min", 0.3)
    #         max_gap = getattr(self.status, "double_pump_max", 1.0)
    #
    #         if min_gap < dt < max_gap:
    #             # Valid double-pump detected
    #             self.direction_1 = 1 - self.direction_1
    #             self.last_pulse_time_1 = time.time()
    #             print(f"DIRECTION 1 CHANGED! Δt={dt:.2f}s -----------------------------")
    #         else:
    #             # record first pump
    #             self.last_pulse_time_1 = time.time()
    #
    #         desired_vel_1 = self.status.enveloppe_1_n
    #
    #     elif isFallingEdge(self.status.emg_1_state):
    #         desired_vel_1 = 0
    #
    #         # --- ADAPTIVE double-pump detection for EMG2 ---
    #     if isRisingEdge(self.status.emg_2_state, 0.67):
    #         pwm_2 = 0.3
    #         dt = time.time() - self.last_pulse_time_2
    #
    #         min_gap = self.status.double_pump_min
    #         max_gap = self.status.double_pump_max
    #         if min_gap < dt < max_gap:
    #             self.direction_2 = 1 - self.direction_2
    #             print(f"DIRECTION 2 CHANGED! Δt={dt:.2f}s -----------------------------------------------------------------")
    #
    #         self.last_pulse_time_2 = time.time()
    #         desired_vel_2 = self.status.enveloppe_2_n
    #
    #     elif isFallingEdge(self.status.emg_2_state):
    #         desired_vel_2 = 0
    #
    #     # --- Velocity control error ---
    #     error_1 = desired_vel_1 - encoder_vel_1
    #     error_2 = desired_vel_2 - encoder_vel_2
    #
    #     # --- Compute control output (PWM and direction) ---
    #     garbage, self.motor_pwm_1 = self.status.controller_1.step(error_1)
    #     garbage, self.motor_pwm_2 = self.status.controller_2.step(error_2)
    #     self.motor_pwm_2 = self.motor_pwm_2/0.3 #0.3 for gear ratio rack and pinion
    #
    #     # --- Apply motor commands ---
    #     # Limiting the rotation form -pi/2 to pi/2

        #joint_vels = joint_velocities_from_end_velocity(encoder_turns_1=encoder_turns_1, encoder_turns_2=encoder_turns_2, p_dot=self.trajectory[self.counter])

        joint_vels = np.array([[ 0.  ,  0.  ],
 [ 0.  ,  0.  ],
 [ 0.  ,  0.  ],
 [ 0.  ,  0.  ],
 [ 0.  ,  0.  ],
 [ 0.  ,  0.  ],
 [ 0.01,  0.  ],
 [ 0.01,  0.  ],
 [ 0.01,  0.  ],
 [ 0.01,  0.  ],
 [ 0.02,  0.  ],
 [ 0.02,  0.  ],
 [ 0.02,  0.  ],
 [ 0.03,  0.01],
 [ 0.03,  0.01],
 [ 0.03,  0.01],
 [ 0.04,  0.01],
 [ 0.04,  0.01],
 [ 0.05,  0.01],
 [ 0.05,  0.01],
 [ 0.06,  0.01],
 [ 0.06,  0.01],
 [ 0.07,  0.01],
 [ 0.07,  0.02],
 [ 0.08,  0.02],
 [ 0.09,  0.02],
 [ 0.09,  0.02],
 [ 0.1 ,  0.02],
 [ 0.11,  0.02],
 [ 0.11,  0.02],
 [ 0.12,  0.02],
 [ 0.13,  0.03],
 [ 0.13,  0.03],
 [ 0.14,  0.03],
 [ 0.15,  0.03],
 [ 0.15,  0.03],
 [ 0.16,  0.03],
 [ 0.17,  0.04],
 [ 0.17,  0.04],
 [ 0.18,  0.04],
 [ 0.19,  0.04],
 [ 0.2 ,  0.04],
 [ 0.2 ,  0.05],
 [ 0.21,  0.05],
 [ 0.22,  0.05],
 [ 0.23,  0.05],
 [ 0.23,  0.05],
 [ 0.24,  0.05],
 [ 0.25,  0.06],
 [ 0.25,  0.06],
 [ 0.26,  0.06],
 [ 0.27,  0.06],
 [ 0.27,  0.07],
 [ 0.28,  0.07],
 [ 0.29,  0.07],
 [ 0.29,  0.07],
 [ 0.3 ,  0.07],
 [ 0.31,  0.08],
 [ 0.31,  0.08],
 [ 0.32,  0.08],
 [ 0.32,  0.08],
 [ 0.33,  0.09],
 [ 0.33,  0.09],
 [ 0.34,  0.09],
 [ 0.34,  0.09],
 [ 0.35,  0.09],
 [ 0.35,  0.1 ],
 [ 0.36,  0.1 ],
 [ 0.36,  0.1 ],
 [ 0.37,  0.1 ],
 [ 0.37,  0.11],
 [ 0.38,  0.11],
 [ 0.38,  0.11],
 [ 0.38,  0.11],
 [ 0.39,  0.12],
 [ 0.39,  0.12],
 [ 0.39,  0.12],
 [ 0.39,  0.12],
 [ 0.4 ,  0.13],
 [ 0.4 ,  0.13],
 [ 0.4 ,  0.13],
 [ 0.4 ,  0.13],
 [ 0.41,  0.14],
 [ 0.41,  0.14],
 [ 0.41,  0.14],
 [ 0.41,  0.14],
 [ 0.41,  0.15],
 [ 0.41,  0.15],
 [ 0.41,  0.15],
 [ 0.41,  0.15],
 [ 0.41,  0.16],
 [ 0.41,  0.16],
 [ 0.41,  0.16],
 [ 0.41,  0.16],
 [ 0.41,  0.17],
 [ 0.41,  0.17],
 [ 0.41,  0.17],
 [ 0.41,  0.17],
 [ 0.41,  0.17],
 [ 0.41,  0.18],
 [ 0.41,  0.18],
 [ 0.4 ,  0.18],
 [ 0.4 ,  0.18],
 [ 0.4 ,  0.19],
 [ 0.4 ,  0.19],
 [ 0.4 ,  0.19],
 [ 0.4 ,  0.19],
 [ 0.39,  0.19],
 [ 0.39,  0.2 ],
 [ 0.39,  0.2 ],
 [ 0.39,  0.2 ],
 [ 0.39,  0.2 ],
 [ 0.38,  0.2 ],
 [ 0.38,  0.21],
 [ 0.38,  0.21],
 [ 0.37,  0.21],
 [ 0.37,  0.21],
 [ 0.37,  0.21],
 [ 0.37,  0.21],
 [ 0.36,  0.22],
 [ 0.36,  0.22],
 [ 0.36,  0.22],
 [ 0.35,  0.22],
 [ 0.35,  0.22],
 [ 0.35,  0.22],
 [ 0.34,  0.23],
 [ 0.34,  0.23],
 [ 0.34,  0.23],
 [ 0.33,  0.23],
 [ 0.33,  0.23],
 [ 0.33,  0.23],
 [ 0.32,  0.23],
 [ 0.32,  0.23],
 [ 0.32,  0.24],
 [ 0.31,  0.24],
 [ 0.31,  0.24],
 [ 0.31,  0.24],
 [ 0.3 ,  0.24],
 [ 0.3 ,  0.24],
 [ 0.3 ,  0.24],
 [ 0.29,  0.24],
 [ 0.29,  0.24],
 [ 0.29,  0.24],
 [ 0.28,  0.24],
 [ 0.28,  0.24],
 [ 0.28,  0.24],
 [ 0.27,  0.24],
 [ 0.27,  0.25],
 [ 0.27,  0.25],
 [ 0.26,  0.25],
 [ 0.26,  0.25],
 [ 0.26,  0.25],
 [ 0.25,  0.25],
 [ 0.25,  0.25],
 [ 0.25,  0.25],
 [ 0.24,  0.25],
 [ 0.24,  0.25],
 [ 0.24,  0.25],
 [ 0.23,  0.25],
 [ 0.23,  0.25],
 [ 0.23,  0.25],
 [ 0.22,  0.25],
 [ 0.22,  0.25],
 [ 0.22,  0.25],
 [ 0.21,  0.24],
 [ 0.21,  0.24],
 [ 0.21,  0.24],
 [ 0.2 ,  0.24],
 [ 0.2 ,  0.24],
 [ 0.2 ,  0.24],
 [ 0.2 ,  0.24],
 [ 0.19,  0.24],
 [ 0.19,  0.24],
 [ 0.19,  0.24],
 [ 0.18,  0.24],
 [ 0.18,  0.24],
 [ 0.18,  0.24],
 [ 0.18,  0.23],
 [ 0.17,  0.23],
 [ 0.17,  0.23],
 [ 0.17,  0.23],
 [ 0.16,  0.23],
 [ 0.16,  0.23],
 [ 0.16,  0.23],
 [ 0.16,  0.23],
 [ 0.15,  0.22],
 [ 0.15,  0.22],
 [ 0.15,  0.22],
 [ 0.15,  0.22],
 [ 0.14,  0.22],
 [ 0.14,  0.22],
 [ 0.14,  0.22],
 [ 0.14,  0.21],
 [ 0.13,  0.21],
 [ 0.13,  0.21],
 [ 0.13,  0.21],
 [ 0.13,  0.21],
 [ 0.13,  0.21],
 [ 0.12,  0.2 ],
 [ 0.12,  0.2 ],
 [ 0.12,  0.2 ],
 [ 0.12,  0.2 ],
 [ 0.11,  0.2 ],
 [ 0.11,  0.19],
 [ 0.11,  0.19],
 [ 0.11,  0.19],
 [ 0.11,  0.19],
 [ 0.1 ,  0.18],
 [ 0.1 ,  0.18],
 [ 0.1 ,  0.18],
 [ 0.1 ,  0.18],
 [ 0.1 ,  0.18],
 [ 0.09,  0.17],
 [ 0.09,  0.17],
 [ 0.09,  0.17],
 [ 0.09,  0.17],
 [ 0.09,  0.16],
 [ 0.09,  0.16],
 [ 0.08,  0.16],
 [ 0.08,  0.16],
 [ 0.08,  0.15],
 [ 0.08,  0.15],
 [ 0.08,  0.15],
 [ 0.07,  0.15],
 [ 0.07,  0.14],
 [ 0.07,  0.14],
 [ 0.07,  0.14],
 [ 0.07,  0.14],
 [ 0.07,  0.13],
 [ 0.06,  0.13],
 [ 0.06,  0.13],
 [ 0.06,  0.13],
 [ 0.06,  0.12],
 [ 0.06,  0.12],
 [ 0.06,  0.12],
 [ 0.06,  0.12],
 [ 0.05,  0.11],
 [ 0.05,  0.11],
 [ 0.05,  0.11],
 [ 0.05,  0.11],
 [ 0.05,  0.1 ],
 [ 0.05,  0.1 ],
 [ 0.05,  0.1 ],
 [ 0.04,  0.1 ],
 [ 0.04,  0.09],
 [ 0.04,  0.09],
 [ 0.04,  0.09],
 [ 0.04,  0.08],
 [ 0.04,  0.08],
 [ 0.04,  0.08],
 [ 0.03,  0.08],
 [ 0.03,  0.07],
 [ 0.03,  0.07],
 [ 0.03,  0.07],
 [ 0.03,  0.07],
 [ 0.03,  0.06],
 [ 0.03,  0.06],
 [ 0.03,  0.06],
 [ 0.03,  0.06],
 [ 0.02,  0.06],
 [ 0.02,  0.05],
 [ 0.02,  0.05],
 [ 0.02,  0.05],
 [ 0.02,  0.05],
 [ 0.02,  0.04],
 [ 0.02,  0.04],
 [ 0.02,  0.04],
 [ 0.02,  0.04],
 [ 0.02,  0.04],
 [ 0.01,  0.03],
 [ 0.01,  0.03],
 [ 0.01,  0.03],
 [ 0.01,  0.03],
 [ 0.01,  0.03],
 [ 0.01,  0.02],
 [ 0.01,  0.02],
 [ 0.01,  0.02],
 [ 0.01,  0.02],
 [ 0.01,  0.02],
 [ 0.01,  0.02],
 [ 0.01,  0.01],
 [ 0.01,  0.01],
 [ 0.01,  0.01],
 [ 0.  ,  0.01],
 [ 0.  ,  0.01],
 [ 0.  ,  0.01],
 [ 0.  ,  0.01],
 [ 0.  ,  0.01],
 [ 0.  ,  0.01],
 [ 0.  ,  0.  ],
 [ 0.  ,  0.  ],
 [ 0.  ,  0.  ],
 [ 0.  ,  0.  ],
 [ 0.  ,  0.  ],
 [ 0.  ,  0.  ],
 [ 0.  ,  0.  ],
 [ 0.  ,  0.  ],
 [ 0.  ,  0.  ],
 [ 0.  ,  0.  ],
 [ 0.  ,  0.  ],
 [ 0.  ,  0.  ],
 [-0.  , -0.  ],
 [-0.  , -0.  ],
 [-0.  , -0.  ],
 [-0.  , -0.  ],
 [-0.  , -0.  ],
 [-0.  , -0.  ],
 [-0.  , -0.  ],
 [-0.01, -0.  ],
 [-0.01, -0.  ],
 [-0.01, -0.  ],
 [-0.01, -0.  ],
 [-0.01, -0.  ],
 [-0.02, -0.01],
 [-0.02, -0.01],
 [-0.02, -0.01],
 [-0.02, -0.01],
 [-0.03, -0.01],
 [-0.03, -0.01],
 [-0.03, -0.01],
 [-0.03, -0.01],
 [-0.04, -0.01],
 [-0.04, -0.01],
 [-0.04, -0.02],
 [-0.05, -0.02],
 [-0.05, -0.02],
 [-0.06, -0.02],
 [-0.06, -0.02],
 [-0.06, -0.02],
 [-0.07, -0.02],
 [-0.07, -0.02],
 [-0.08, -0.03],
 [-0.08, -0.03],
 [-0.09, -0.03],
 [-0.09, -0.03],
 [-0.1 , -0.03],
 [-0.1 , -0.03],
 [-0.11, -0.04],
 [-0.11, -0.04],
 [-0.12, -0.04],
 [-0.12, -0.04],
 [-0.13, -0.04],
 [-0.13, -0.04],
 [-0.14, -0.05],
 [-0.14, -0.05],
 [-0.15, -0.05],
 [-0.15, -0.05],
 [-0.16, -0.05],
 [-0.17, -0.05],
 [-0.17, -0.06],
 [-0.18, -0.06],
 [-0.18, -0.06],
 [-0.19, -0.06],
 [-0.2 , -0.06],
 [-0.2 , -0.06],
 [-0.21, -0.06],
 [-0.21, -0.07],
 [-0.22, -0.07],
 [-0.23, -0.07],
 [-0.23, -0.07],
 [-0.24, -0.07],
 [-0.25, -0.07],
 [-0.25, -0.08],
 [-0.26, -0.08],
 [-0.27, -0.08],
 [-0.27, -0.08],
 [-0.28, -0.08],
 [-0.29, -0.08],
 [-0.3 , -0.08],
 [-0.3 , -0.08],
 [-0.31, -0.09],
 [-0.32, -0.09],
 [-0.32, -0.09],
 [-0.33, -0.09],
 [-0.34, -0.09],
 [-0.35, -0.09],
 [-0.35, -0.09],
 [-0.36, -0.09],
 [-0.37, -0.09],
 [-0.37, -0.09],
 [-0.38, -0.1 ],
 [-0.39, -0.1 ],
 [-0.4 , -0.1 ],
 [-0.4 , -0.1 ],
 [-0.41, -0.1 ],
 [-0.42, -0.1 ],
 [-0.43, -0.1 ],
 [-0.43, -0.1 ],
 [-0.44, -0.1 ],
 [-0.45, -0.1 ],
 [-0.46, -0.1 ],
 [-0.46, -0.1 ],
 [-0.47, -0.1 ],
 [-0.48, -0.1 ],
 [-0.49, -0.1 ],
 [-0.49, -0.1 ],
 [-0.5 , -0.1 ],
 [-0.51, -0.1 ],
 [-0.52, -0.1 ],
 [-0.52, -0.1 ],
 [-0.53, -0.1 ],
 [-0.54, -0.1 ],
 [-0.54, -0.1 ],
 [-0.55, -0.1 ],
 [-0.56, -0.1 ],
 [-0.57, -0.09],
 [-0.57, -0.09],
 [-0.58, -0.09],
 [-0.59, -0.09],
 [-0.59, -0.09],
 [-0.6 , -0.09],
 [-0.61, -0.09],
 [-0.61, -0.09],
 [-0.62, -0.09],
 [-0.63, -0.08],
 [-0.63, -0.08],
 [-0.64, -0.08],
 [-0.64, -0.08],
 [-0.65, -0.08],
 [-0.66, -0.08],
 [-0.66, -0.07],
 [-0.67, -0.07],
 [-0.67, -0.07],
 [-0.68, -0.07],
 [-0.68, -0.07],
 [-0.69, -0.06],
 [-0.69, -0.06],
 [-0.7 , -0.06],
 [-0.7 , -0.06],
 [-0.71, -0.06],
 [-0.71, -0.05],
 [-0.71, -0.05],
 [-0.72, -0.05],
 [-0.72, -0.05],
 [-0.72, -0.04],
 [-0.73, -0.04],
 [-0.73, -0.04],
 [-0.73, -0.04],
 [-0.74, -0.03],
 [-0.74, -0.03],
 [-0.74, -0.03],
 [-0.74, -0.03],
 [-0.74, -0.02],
 [-0.75, -0.02],
 [-0.75, -0.02],
 [-0.75, -0.01],
 [-0.75, -0.01],
 [-0.75, -0.01],
 [-0.75, -0.01],
 [-0.75, -0.  ],
 [-0.75, -0.  ],
 [-0.75,  0.  ],
 [-0.75,  0.  ],
 [-0.75,  0.01],
 [-0.75,  0.01],
 [-0.75,  0.01],
 [-0.75,  0.02],
 [-0.75,  0.02],
 [-0.74,  0.02],
 [-0.74,  0.02],
 [-0.74,  0.03],
 [-0.74,  0.03],
 [-0.74,  0.03],
 [-0.73,  0.04],
 [-0.73,  0.04],
 [-0.73,  0.04],
 [-0.72,  0.04],
 [-0.72,  0.05],
 [-0.72,  0.05],
 [-0.71,  0.05],
 [-0.71,  0.05],
 [-0.7 ,  0.05],
 [-0.7 ,  0.06],
 [-0.7 ,  0.06],
 [-0.69,  0.06],
 [-0.69,  0.06],
 [-0.68,  0.07],
 [-0.68,  0.07],
 [-0.67,  0.07],
 [-0.66,  0.07],
 [-0.66,  0.07],
 [-0.65,  0.08],
 [-0.65,  0.08],
 [-0.64,  0.08],
 [-0.64,  0.08],
 [-0.63,  0.08],
 [-0.62,  0.08],
 [-0.62,  0.08],
 [-0.61,  0.09],
 [-0.6 ,  0.09],
 [-0.6 ,  0.09],
 [-0.59,  0.09],
 [-0.58,  0.09],
 [-0.58,  0.09],
 [-0.57,  0.09],
 [-0.56,  0.09],
 [-0.56,  0.09],
 [-0.55,  0.09],
 [-0.54,  0.1 ],
 [-0.53,  0.1 ],
 [-0.53,  0.1 ],
 [-0.52,  0.1 ],
 [-0.51,  0.1 ],
 [-0.5 ,  0.1 ],
 [-0.5 ,  0.1 ],
 [-0.49,  0.1 ],
 [-0.48,  0.1 ],
 [-0.47,  0.1 ],
 [-0.47,  0.1 ],
 [-0.46,  0.1 ],
 [-0.45,  0.1 ],
 [-0.44,  0.1 ],
 [-0.44,  0.1 ],
 [-0.43,  0.1 ],
 [-0.42,  0.1 ],
 [-0.41,  0.1 ],
 [-0.41,  0.1 ],
 [-0.4 ,  0.1 ],
 [-0.39,  0.09],
 [-0.38,  0.09],
 [-0.38,  0.09],
 [-0.37,  0.09],
 [-0.36,  0.09],
 [-0.36,  0.09],
 [-0.35,  0.09],
 [-0.34,  0.09],
 [-0.33,  0.09],
 [-0.33,  0.09],
 [-0.32,  0.09],
 [-0.31,  0.09],
 [-0.3 ,  0.08],
 [-0.3 ,  0.08],
 [-0.29,  0.08],
 [-0.28,  0.08],
 [-0.28,  0.08],
 [-0.27,  0.08],
 [-0.26,  0.08],
 [-0.26,  0.07],
 [-0.25,  0.07],
 [-0.24,  0.07],
 [-0.24,  0.07],
 [-0.23,  0.07],
 [-0.22,  0.07],
 [-0.22,  0.07],
 [-0.21,  0.06],
 [-0.2 ,  0.06],
 [-0.2 ,  0.06],
 [-0.19,  0.06],
 [-0.18,  0.06],
 [-0.18,  0.06],
 [-0.17,  0.05],
 [-0.17,  0.05],
 [-0.16,  0.05],
 [-0.15,  0.05],
 [-0.15,  0.05],
 [-0.14,  0.05],
 [-0.14,  0.04],
 [-0.13,  0.04],
 [-0.13,  0.04],
 [-0.12,  0.04],
 [-0.12,  0.04],
 [-0.11,  0.04],
 [-0.11,  0.04],
 [-0.1 ,  0.03],
 [-0.1 ,  0.03],
 [-0.09,  0.03],
 [-0.09,  0.03],
 [-0.08,  0.03],
 [-0.08,  0.03],
 [-0.07,  0.02],
 [-0.07,  0.02],
 [-0.06,  0.02],
 [-0.06,  0.02],
 [-0.06,  0.02],
 [-0.05,  0.02],
 [-0.05,  0.02],
 [-0.04,  0.02],
 [-0.04,  0.01],
 [-0.04,  0.01],
 [-0.03,  0.01],
 [-0.03,  0.01],
 [-0.03,  0.01],
 [-0.03,  0.01],
 [-0.02,  0.01],
 [-0.02,  0.01],
 [-0.02,  0.01],
 [-0.02,  0.01],
 [-0.01,  0.  ],
 [-0.01,  0.  ],
 [-0.01,  0.  ],
 [-0.01,  0.  ],
 [-0.01,  0.  ],
 [-0.  ,  0.  ],
 [-0.  ,  0.  ],
 [-0.  ,  0.  ],
 [-0.  ,  0.  ],
 [-0.  ,  0.  ],
 [-0.  ,  0.  ],
 [-0.  ,  0.  ],
 [ 0.  ,  0.  ]])

        self.trajectory_1 = -joint_vels[self.counter, 0]
        self.trajectory_2 = joint_vels[self.counter, 1]

        self.status.serial.set(0, self.encoder_vel_1)
        self.status.serial.set(1, self.trajectory_1)
        self.status.serial.set(2, self.trajectory_error_1)
        self.status.serial.set(3, self.encoder_vel_2)
        self.status.serial.set(4, self.trajectory_2)
        self.status.serial.set(5, self.trajectory_error_2)
        self.status.serial.set(6, self.encoder_turns_1)
        self.status.serial.send()





        print(len(self.trajectory) - 1)
        if self.counter < len(joint_vels) - 1:

            self.encoder_vel_1 = ((encoder_turns_1 - getattr(self, "prev_enc_1", 0)) / self.status.t_step) * (2 * np.pi)
            self.encoder_vel_2 = ((encoder_turns_2 - getattr(self, "prev_enc_2", 0)) / self.status.t_step) * (2 * np.pi * 0.025)

            self.prev_enc_1 = encoder_turns_1
            self.prev_enc_2 = encoder_turns_2

            self.trajectory_error_1 = self.trajectory_1 - self.encoder_vel_1
            self.trajectory_error_2 = self.trajectory_2 - self.encoder_vel_2

            direction_1, pwm_1 = self.status.velocity_controller_1.step(self.trajectory_error_1)
            direction_2, pwm_2 = self.status.velocity_controller_2.step(self.trajectory_error_2)

            direction_2 = 1 - direction_2
            direction_1 = direction_1

            self.status.motor_1.step(direction_1, pwm_1)
            self.status.motor_2.step(direction_2, pwm_2)
            self.counter += 1

        else:

            self.encoder_vel_1 = ((encoder_turns_1 - getattr(self, "prev_enc_1", 0)) / self.status.t_step) * (2 * np.pi)
            self.encoder_vel_2 = ((encoder_turns_2 - getattr(self, "prev_enc_2", 0)) / self.status.t_step) * (2 * np.pi * 0.025)
            self.prev_enc_1 = encoder_turns_1
            self.prev_enc_2 = encoder_turns_2

            self.trajectory_error_1 = 0 - self.encoder_vel_1
            self.trajectory_error_2 = 0 - self.encoder_vel_2

            direction_1, pwm_1 = self.status.velocity_controller_1.step(self.trajectory_error_1)
            direction_2, pwm_2 = self.status.velocity_controller_2.step(self.trajectory_error_2)

            direction_2 = 1 - direction_2
            direction_1 = direction_1

            self.status.motor_1.step(direction_1, pwm_1)
            self.status.motor_2.step(direction_2, pwm_2)

       # else:
            # error_1 = self.final_positions[0] - encoder_turns_1
            # error_2 = self.final_positions[1] - encoder_turns_2
            #
            # direction_1, pwm_1 = self.status.position_controller_1.step(error_1)
            # direction_2, pwm_2 = self.status.position_controller_2.step(error_2)
            #
            # direction_2 = direction_2
            #
            # self.status.motor_1.step(direction_1, pwm_1)
            # self.status.motor_2.step(direction_2, pwm_2)


        gstring = (
            f"State: Moving  |  Controller error 1: {self.trajectory_error_1:.4f}   |   Desired value 1: {self.trajectory_1:.4f}  |   Real value 1: {encoder_turns_1:.4f}")
        fstring = (
            f"State: Moving  |    Controller error 2: {self.trajectory_error_2:.4f}   |   Desired value 2: {self.trajectory_2:.4f}  |  Real value 2: {encoder_turns_2:.4f}")
        print(gstring)
        print(fstring)


        # if -0.25 < encoder_turns_1 < 0.25:
        #     #approaching positive limit
        #     if self.direction_1 == 0 and encoder_turns_1 > 0.2:
        #         adjusted_pwm_1 = max(0, pwm_1 * (0.25 - encoder_turns_1)/0.05)
        #         self.status.motor_1.step(self.direction_1, adjusted_pwm_1)
        #         print("slowing down")
        #     #approaching negative limit
        #     elif self.direction_1 == 1 and encoder_turns_1 < -0.2:
        #         adjusted_pwm_1 = max(0, pwm_1 * (0.25 + encoder_turns_1)/0.05)
        #         self.status.motor_1.step(self.direction_1, adjusted_pwm_1)
        #         print("slowing down")
        #     else:
        #         self.status.motor_1.step(self.direction_1, self.motor_pwm_1)
        #
        # elif encoder_turns_1 <= -0.25 and self.direction_1 == 0:
        #     self.status.motor_1.step(self.direction_1, pwm_1)
        #     print("Limito neg")
        # elif encoder_turns_1 >= 0.25 and self.direction_1 == 1:
        #     self.status.motor_1.step(self.direction_1, pwm_1)
        #     print("Limito pos")
        # else:
        #     self.status.motor_1.step(self.direction_1, 0)
        # #self.status.motor_1.step(self.motor_direction_1, self.motor_pwm_1)
        #
        # # Limiting the translation form 0 to 2.2
        # if 0 <= encoder_turns_1 < 2.2:
        #
        #     #approaching positive limit
        #     if self.direction_2 == 0 and encoder_turns_2 > 2.0:
        #         adjusted_pwm_2 = max(0, pwm_2 * (0.25 - encoder_turns_2)/0.05)
        #         self.status.motor_2.step(self.direction_2, adjusted_pwm_2)
        #         print("slowing down")
        #     #approaching negative limit
        #     elif self.direction_2 == 1 and encoder_turns_2 < 0.2:
        #         adjusted_pwm_2 = max(0, pwm_2 * (0.25 + encoder_turns_2)/0.05)
        #         self.status.motor_2.step(self.direction_2, adjusted_pwm_2)
        #         print("slowing down")
        #     else:
        #         self.status.motor_2.step(self.direction_2, self.motor_pwm_2)
        #
        # elif encoder_turns_2 <= 0 and self.direction_2 == 0:
        #     self.status.motor_2.step(self.direction_2, pwm_2)
        #     print("Limito neg")
        # elif encoder_turns_2 >= 2.2 and self.direction_2 == 1:
        #     self.status.motor_2.step(self.direction_2, pwm_2)
        #     print("Limito pos")
        # else:
        #     self.status.motor_2.step(self.direction_2, 0)


        # --- Logging / debug ---
        # Print PWM to serial (PuTTy or Tera Term)


            # Plot Desired value | Real value | Error in uscope
        # self.status.serial.set(0, self.status.emg_1_state)
        # self.status.serial.set(1, encoder_turns_1)
        # self.status.serial.set(2, self.status.emg_1_state - encoder_turns_1)
        #
        # self.status.serial.set(3, self.status.emg_2_state)
        # self.status.serial.set(4, encoder_turns_2)
        # self.status.serial.set(5, self.status.emg_2_state - encoder_turns_2)
        #
        # self.status.serial.send()




    # Guard action
    def guard(self):
        return (self.status.current_state == States.READING and
                self.status.button_state)  # Check whether button is pressed and the current state is READING, if yes: switch to MOVING (state_machine.py: for loop in step function)

    def exit(self):
        self.status.leds[2].off()  # Red LED off


def isRisingEdge(emg_value, threshold =0.4):
    return emg_value > threshold
def isFallingEdge(emg_value, threshold=0.2):
    return emg_value < threshold
