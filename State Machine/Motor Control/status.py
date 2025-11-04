# Import modules/classes
from machine import Pin
from pyb import LED, Switch
from biorobotics import AnalogIn, Encoder, SerialPC
from motor import Motor
from controller import PIDController, Controller, PIDController_vel
from filter import filter
import time as time

#States class to define all the possible states for the state machine
class States(object):
    HOME = "Home"
    CALIBRATING = "Calibrating"
    MOVING = "Moving"
    WATERING = "Watering"


# Status class
class Status(object):
    """
    Holds all the relevant system information, sensors, motors, controllers, and states to describe the configuration of the system at any given time.
    """
    def __init__(self):


        self.double_pump_max_1 = 0
        self.double_pump_min_1 = 0
        self.double_pump_max_2 = 0
        self.double_pump_min_2 = 0
        self.motor_2_offset = 0.6465 # Offset for motor 2 position
        self.current_state = States.HOME  # Starting state is waiting
        self.button_state = 0  # Starting button state is false
        self.pinion_radius = 0.025  # Pinion radius in meters
        self.t_step = 1 / Pins.ticker_frequency  # Ticker frequency from Pins class

        self.blue_switch = Pin(Pins.BLUESWITCH,Pin.IN)  # Define blue switch pin using Pins class attributes
        self.valve_switch = Pin(Pins.VALVE, Pin.OUT)  # Define valve switch pin

        self.encoder_1 = Encoder(Pins.ENCODER_LEADING_1,
                                 Pins.ENCODER_FALLING_1)  # Define encoder 1 counter using Pins class attributes
        self.encoder_2 = Encoder(Pins.ENCODER_LEADING_2,
                                 Pins.ENCODER_FALLING_2)  # Define encoder 2 counter using Pins class attributes

        self.serial = SerialPC(8)  # Initialize serial printing

        # Initialize both motors
        self.motor_1 = Motor(pin_direction=Pins.DIRECTION_1, pin_pwm=Pins.MOTORPWM_1, pwm_frequency=100)
        self.motor_2 = Motor(pin_direction=Pins.DIRECTION_2, pin_pwm=Pins.MOTORPWM_2, pwm_frequency=100)

        # Define filter values
        self.filter_2_a = [1, -1.114131915372955, 1.874488325826254, -0.889711994247088, 0.641351538057563]
        self.filter_2_b = [0.800592403464570, -1.001921954810021, 1.914655056954676, -1.001921954810021, 0.800592403464570]

        #Position and velocity controllers for both motors
        self.position_controller_1 = PIDController(t_step=1 / Pins.ticker_frequency, p_gain=13.67, i_gain=1, d_gain=1.95)
        self.position_controller_2 = PIDController(t_step=1 / Pins.ticker_frequency, p_gain=9.6, i_gain=1.0, d_gain=1.95)

        self.velocity_controller_1 = PIDController_vel(t_step=1 / Pins.ticker_frequency,  p_gain=70.062, i_gain=162.7089, d_gain=02.75, M_eff=0.0196, B_eff=0.07)
        self.velocity_controller_2 = PIDController_vel(t_step=1 / Pins.ticker_frequency, p_gain=70.062, i_gain=162.7089, d_gain=02.75, M_eff = 0.15, B_eff = 0.45)


        #Setting up High-pass filters for all EMG signals
        self.HP_5_emg1 = filter(-1.4190, 0.5533, 0.7431, -1.4861, 0.7431)
        self.HP_5_emg2 = filter(-1.4190, 0.5533, 0.7431, -1.4861, 0.7431)
        self.HP_5_emg3 = filter(-1.4190, 0.5533, 0.7431, -1.4861, 0.7431)

        #Setting up Low-pass filters for all EMG signals
        self.LP_5_emg1 = filter(-1.8817, 0.8883, 0.0017, 0.0033, 0.0017)
        self.LP_5_emg2 = filter(-1.8817, 0.8883, 0.0017, 0.0033, 0.0017)
        self.LP_5_emg3 = filter(-1.8817, 0.8883, 0.0017, 0.0033, 0.0017)

        # Define emg input pins
        self.emg_1 = AnalogIn(Pins.EMG_1)
        self.emg_2 = AnalogIn(Pins.EMG_2)
        self.emg_3 = AnalogIn(Pins.EMG_3)
        self.emg_1_state = 0
        self.emg_2_state = 0
        self.emg_3_state = 0  # Initial emg state set to 0

        self.enveloppeThreshold_1 = 0.20
        self.enveloppeThreshold_2 = 0.20
        self.enveloppeThreshold_3 = 0.20 # Threshold for enveloppe activation

        self.maxEnveloppe_1 = 0.001
        self.maxEnveloppe_2 = 0.001
        self.maxEnveloppe_3 = 0.001  # Initial maximum enveloppe 2 (calibration)

        # Time of last blue button press and current time. Used in simulated debouncing.
        self.lastBlueButtonPressTime = 0
        self.currentTime = 0

        self.water_debounce_time = 0
        self.water_debounce_max = 0.67 * Pins.ticker_frequency

        # Define LEDS using pyb LED module
        self.leds = [
            LED(1),  # green
            LED(2),  # yellow
            LED(3)  # red
        ]

        return

    # Update sensor function, executed every time step
    def update_sensors(self):

        #Logic to read blue button and account for bounce.
        if self.lastBlueButtonPressTime == 0:
            self.lastBlueButtonPressTime = time.time()
            self.button_state = self.blue_switch.value()
        elif time.time() - self.lastBlueButtonPressTime > 1:
            self.lastBlueButtonPressTime = time.time()
            self.button_state = self.blue_switch.value()
        else:
            self.button_state = 0


        #Read and process EMG signals
        # 1: Differential signal
        EMGdiff_1 = self.emg_1.read()
        EMGdiff_2 = self.emg_2.read()
        EMGdiff_3 = self.emg_3.read()

        # 2️: High-pass filter
        HPfilteredEMG_1 = self.HP_5_emg1.filter(EMGdiff_1)
        HPfilteredEMG_2 = self.HP_5_emg2.filter(EMGdiff_2)
        HPfilteredEMG_3 = self.HP_5_emg3.filter(EMGdiff_3)

        # 3️:  Rectify
        rectified_1 = abs(HPfilteredEMG_1)
        rectified_2 = abs(HPfilteredEMG_2)
        rectified_3 = abs(HPfilteredEMG_3)

        # 4️:  Low-pass filter (envelope)
        self.enveloppe_1 = self.LP_5_emg1.filter(rectified_1)
        self.enveloppe_2 = self.LP_5_emg2.filter(rectified_2)
        self.enveloppe_3 = self.LP_5_emg3.filter(rectified_3)

        # Normalize enveloppe values
        self.enveloppe_1_n = self.enveloppe_1 / self.maxEnveloppe_1
        self.enveloppe_2_n = self.enveloppe_2 / self.maxEnveloppe_2
        self.enveloppe_3_n = self.enveloppe_3 / self.maxEnveloppe_3
        
        # Insert enveloppe values into emg state variables
        self.emg_1_state = self.enveloppe_1_n
        self.emg_2_state = self.enveloppe_2_n
        self.emg_3_state = self.enveloppe_3_n

        return


# Pins class: Defines all relevant pin names for connections on the board
class Pins(object):

    # EMG PINS
    EMG_1 = "A0"
    EMG_2 = "A1"
    EMG_3 = "A2"

    # BLUE SWITCH PIN
    BLUESWITCH = "C13"

    # MOTOR 1 PINS
    MOTORPWM_1 = "D5"  # Motor PWM
    DIRECTION_1 = "D4"  # Motor direction
    ENCODER_LEADING_1 = "D11"  # Encoder leading pin
    ENCODER_FALLING_1 = "D12"  # Encoder falling pin

    # MOTOR 2 PINS
    MOTORPWM_2 = "D6"  # Motor PWM
    DIRECTION_2 = "D7"  # Motor direction
    ENCODER_LEADING_2 = "D0"  # Encoder leading pin
    ENCODER_FALLING_2 = "D1"  # Encoder falling pin


    VALVE = 'D13'

    # Ticker frequency
    ticker_frequency = 100  # Hz

    # Calibration time
    calibration_time = 0.5  # Minutes
