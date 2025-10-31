# Import modules/classes
from machine import Pin
from pyb import LED, Switch
from biorobotics import AnalogIn, Encoder, SerialPC
from motor import Motor
from controller import PIDController, Controller
from filter import filter
import time as time


# from main import ticker_frequency

# State attributes, used in state_machine.py to create state_action library (in __init__())
class States(object):
    WAITING = "Waiting"
    READING = "Reading"
    MOVING = "Moving"
    WATERING = "Watering"


# Status class
class Status(object):
    # Initialize
    def __init__(self):
        self.double_pump_max = 0
        self.double_pump_min = 0


        self.current_state = States.WAITING  # Starting state is waiting
        self.button_state = False  # Starting button state is false

        self.pinion_radius = 0.025  # Pinion radius in meters

        # Define LEDS using pyb LED module
        self.leds = [
            LED(1),  # green
            LED(2),  # yellow
            LED(3)  # red
        ]
        self.t_step = 1 / Pins.ticker_frequency  # Ticker frequency from Pins class

        self.blue_switch = Pin(Pins.BLUESWITCH,Pin.IN)  # Define blue switch pin using Pins class attributes
        self.valve_switch = Pin(Pins.VALVE, Pin.OUT)  # Define valve switch pin

        self.encoder_1 = Encoder(Pins.ENCODER_LEADING_1,
                                 Pins.ENCODER_FALLING_1)  # Define encoder 1 counter using Pins class attributes
        self.encoder_2 = Encoder(Pins.ENCODER_LEADING_2,
                                 Pins.ENCODER_FALLING_2)  # Define encoder 2 counter using Pins class attributes

        self.serial = SerialPC(7)  # Initialize serial printing

        # Initialize motors and controllers
        self.motor_1 = Motor(pin_direction=Pins.DIRECTION_1, pin_pwm=Pins.MOTORPWM_1, pwm_frequency=100)
        self.controller_1 = PIDController(t_step=1 / Pins.ticker_frequency, p_gain=2, i_gain=0.0, d_gain=0.0)

        self.filter_2_a = [1, -1.114131915372955, 1.874488325826254, -0.889711994247088, 0.641351538057563]
        self.filter_2_b = [0.800592403464570, -1.001921954810021, 1.914655056954676, -1.001921954810021, 0.800592403464570]

        # self.position_controller_1 = PIDController(t_step=1 / Pins.ticker_frequency, p_gain=32, i_gain=0.0, d_gain=7.95)
        # self.position_controller_2 = PIDController(t_step=1 / Pins.ticker_frequency, p_gain=32, i_gain=0.0, d_gain=7.95)

        self.position_controller_1 = PIDController(t_step=1 / Pins.ticker_frequency, p_gain=11.6, i_gain=1.8, d_gain=1.95)
        self.position_controller_2 = PIDController(t_step=1 / Pins.ticker_frequency, p_gain=9.6, i_gain=1.0, d_gain=1.95)

        self.velocity_controller_1 = PIDController(t_step=1 / Pins.ticker_frequency,  p_gain=70.062, i_gain=162.7089, d_gain=02.75)
        self.velocity_controller_2 = PIDController(t_step=1 / Pins.ticker_frequency, p_gain=70.062, i_gain=162.7089, d_gain=02.75)

        self.motor_2 = Motor(pin_direction=Pins.DIRECTION_2, pin_pwm=Pins.MOTORPWM_2, pwm_frequency=100)
        self.controller_2 = PIDController(t_step=1 / Pins.ticker_frequency, p_gain=2, i_gain=0.0, d_gain=0.0)

        self.HP_5_emg1 = filter(-1.4190, 0.5533, 0.7431, -1.4861, 0.7431)
        self.HP_5_emg2 = filter(-1.4190, 0.5533, 0.7431, -1.4861, 0.7431)
        self.HP_5_emg3 = filter(-1.4190, 0.5533, 0.7431, -1.4861, 0.7431)

        self.LP_5_emg1 = filter(-1.8817, 0.8883, 0.0017, 0.0033, 0.0017)
        self.LP_5_emg2 = filter(-1.8817, 0.8883, 0.0017, 0.0033, 0.0017)
        self.LP_5_emg3 = filter(-1.8817, 0.8883, 0.0017, 0.0033, 0.0017)

        # Define emg input pins, positive and negative emg's
        self.emg_1 = AnalogIn(Pins.EMG_1)
        self.emg_2 = AnalogIn(Pins.EMG_2)
        self.emg_3 = AnalogIn(Pins.EMG_3)
        self.emg_1_state = 0  # Initial emg state set to 0
        self.emg_2_state = 0  # Initial emg state set to 0
        self.emg_3_state = 0  # Initial emg state set to 0

        self.enveloppeThreshold_1 = 0.20  # Threshold values for grip detection, emg signal 1
        self.enveloppeThreshold_2 = 0.20  # Threshold values for grip detection, emg signal 2
        self.enveloppeThreshold_3 = 0.20  # Threshold values for grip detection, emg signal 3
        self.debugString = ""

        self.maxEnveloppe_1 = 0.001  # Initial maximum enveloppe 1 (calibration)
        self.maxEnveloppe_2 = 0.001  # Initial maximum enveloppe 2 (calibration)
        self.maxEnveloppe_3 = 0.001  # Initial maximum enveloppe 2 (calibration)
        self.counter = 0

        self.lastBlueButtonPressTime = 0
        self.currentTime = 0

        self.water_debounce_time = 0
        self.water_debounce_max = 0.67 * Pins.ticker_frequency

        return

    # Update sensor function, executed every time step
    def update_sensors(self):
        


        if self.lastBlueButtonPressTime == 0:
            self.lastBlueButtonPressTime = time.time()
            self.button_state = self.blue_switch.value()
        elif time.time() - self.lastBlueButtonPressTime > 1:
            self.lastBlueButtonPressTime = time.time()
            self.button_state = self.blue_switch.value()
        else:
            self.button_state = 0

        
        print(f"BLUE BUTTON: {self.button_state}")

        self.counter = self.counter + 1

        ### READ AND PROCESS EMG DATA ###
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

    ## EMG PINS
    EMG_1 = "A0"
    EMG_2 = "A1"
    EMG_3 = "A2"

    ## BLUE SWITCH PIN
    BLUESWITCH = "C13"

    ## MOTOR 1 PINS
    MOTORPWM_1 = "D5"  # Motor PWM
    DIRECTION_1 = "D4"  # Motor direction
    ENCODER_LEADING_1 = "D11"  # Encoder leading pin
    ENCODER_FALLING_1 = "D12"  # Encoder falling pin

    ## MOTOR 2 PINS
    MOTORPWM_2 = "D6"  # Motor PWM
    DIRECTION_2 = "D7"  # Motor direction
    ENCODER_LEADING_2 = "D0"  # Encoder leading pin
    ENCODER_FALLING_2 = "D1"  # Encoder falling pin
    VALVE = 'D13'
    ## Ticker frequency
    ticker_frequency = 100  # Hz

    ## Calibration time
    calibration_time = 0.5  # Minutes
