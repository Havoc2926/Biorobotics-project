# Import modules/classes
from machine import Pin
from pyb import LED, Switch
from biorobotics import AnalogIn, Encoder, SerialPC
from motor import Motor
from controller import PIDController, Controller
from filter import filter


# from main import ticker_frequency

# State attributes, used in state_machine.py to create state_action library (in __init__())
class States(object):
    WAITING = "Waiting"
    READING = "Reading"
    MOVING = "Moving"


# Status class
class Status(object):
    # Initialize
    def __init__(self):
        self.current_state = States.WAITING  # Starting state is waiting
        self.button_state = False  # Starting button state is false

        # Define LEDS using pyb LED module
        self.leds = [
            LED(1),  # green
            LED(2),  # yellow
            LED(3)  # red
        ]
        self.ticker_frequency = 1 / Pins.ticker_frequency  # Ticker frequency from Pins class

        self.blue_switch = Pin(Pins.BLUESWITCH)  # Define blue switch pin using Pins class attributes

        # self.potmeter_1 = AnalogIn(Pins.POTMETER_1)                               # Define potmeter 1 pin using Pins class attributes
        # self.potmeter_2 = AnalogIn(Pins.POTMETER_2)                               # Define potmeter 2 pin using Pins class attributes
        # self.potmeter_state_1 = 0                                                 # Initial potmeter 1 state = 0
        # self.potmeter_state_2 = 0                                                 # Initial potmeter 2 state = 0

        self.encoder_1 = Encoder(Pins.ENCODER_LEADING_1,
                                 Pins.ENCODER_FALLING_1)  # Define encoder 1 counter using Pins class attributes
        self.encoder_2 = Encoder(Pins.ENCODER_LEADING_2,
                                 Pins.ENCODER_FALLING_2)  # Define encoder 2 counter using Pins class attributes

        self.serial = SerialPC(6)  # Initialize serial printing

        # Initialize motors and controllers
        self.motor_1 = Motor(pin_direction=Pins.DIRECTION_1, pin_pwm=Pins.MOTORPWM_1, pwm_frequency=100)
        self.controller_1 = PIDController(t_step=1 / Pins.ticker_frequency, p_gain=2, i_gain=0.0, d_gain=0.0)

        self.position_controller_1 = PIDController(t_step=1 / Pins.ticker_frequency, p_gain=32, i_gain=0.0, d_gain=7.95)
        self.position_controller_2 = PIDController(t_step=1 / Pins.ticker_frequency, p_gain=32, i_gain=0.0, d_gain=7.95)

        self.motor_2 = Motor(pin_direction=Pins.DIRECTION_2, pin_pwm=Pins.MOTORPWM_2, pwm_frequency=100)
        self.controller_2 = PIDController(t_step=1 / Pins.ticker_frequency, p_gain=2, i_gain=0.0, d_gain=0.0)

        # Initialize filters
            #previous values
            #self.HP_5_emg1 = filter(-1.4190, 0.5533, 0.7431, -1.4861, 0.7431)
            #self.HP_5_emg2 = filter(-1.4190, 0.5533, 0.7431, -1.4861, 0.7431)

            #self.LP_5_emg1 = filter(-1.9408, 0.9425, 4.2597e-4, 8.5194e-4, 4.2597e-4)
            #self.LP_5_emg2 = filter(-1.9408, 0.9425, 4.2597e-4, 8.5194e-4, 4.2597e-4)


        self.HP_5_emg1 = filter(-1.4190, 0.5533, 0.7431, -1.4861, 0.7431)
        self.HP_5_emg2 = filter(-1.4190, 0.5533, 0.7431, -1.4861, 0.7431)

        self.LP_5_emg1 = filter(-1.8817, 0.8883, 0.0017, 0.0033, 0.0017)
        self.LP_5_emg2 = filter(-1.8817, 0.8883, 0.0017, 0.0033, 0.0017)

        # Define emg input pins, positive and negative emg's
        self.emg_1 = AnalogIn(Pins.EMG_1)
        self.emg_2 = AnalogIn(Pins.EMG_2)
        self.emg_1_state = 0  # Initial emg state set to 0
        self.emg_2_state = 0  # Initial emg state set to 0

        self.enveloppeThreshold_1 = 0.20  # Threshold values for grip detection, emg signal 1
        self.enveloppeThreshold_2 = 0.20  # Threshold values for grip detection, emg signal 2
        self.debugString = ""

        self.maxEnveloppe_1 = 0.001  # Initial maximum enveloppe 1 (calibration)
        self.maxEnveloppe_2 = 0.001  # Initial maximum enveloppe 2 (calibration)
        self.counter = 0
        return

    # Update sensor function, executed every time step
    def update_sensors(self):
        self.button_state = self.blue_switch.value()  # Button state (0/1)

        self.counter = self.counter + 1

        # self.potmeter_state_1 = self.potmeter_1.read()      # Potmeter state (float between 0 and 1)
        # self.potmeter_state_2 = self.potmeter_2.read()

        ### READ AND PROCESS EMG DATA ###
        # 1: Differential signal
        EMGdiff_1 = self.emg_1.read()
        EMGdiff_2 = self.emg_2.read()

        # 2️: High-pass filter
        HPfilteredEMG_1 = self.HP_5_emg1.filter(EMGdiff_1)
        HPfilteredEMG_2 = self.HP_5_emg2.filter(EMGdiff_2)

        # 3️:  Rectify
        rectified_1 = abs(HPfilteredEMG_1)
        rectified_2 = abs(HPfilteredEMG_2)

        # 4️:  Low-pass filter (envelope)
        enveloppe_1 = self.LP_5_emg1.filter(rectified_1)
        enveloppe_2 = self.LP_5_emg2.filter(rectified_2)

        # After certain amount of ticks, reset maximum enveloppe value and recalibrate to counter fatigue effect. ticker frequency * 60 * calibration time = calibration time in minutes
        if self.counter > Pins.ticker_frequency * 60 * Pins.calibration_time:
            self.counter = 0
            self.maxEnveloppe_1 = 0.001
            self.maxEnveloppe_2 = 0.001

        # If enveloppe 1 is larger then maximum measured value, update maximum measured value

        self.maxEnveloppe_1 = max(self.maxEnveloppe_1, enveloppe_1)

        # If enveloppe 2 is larger then maximum measured value, update maximum measured value
        self.maxEnveloppe_2 = max(self.maxEnveloppe_2, enveloppe_2)

        # Normalize enveloppe values
        enveloppe_1 = enveloppe_1 / self.maxEnveloppe_1
        enveloppe_2 = enveloppe_2 / self.maxEnveloppe_2

        # Insert enveloppe values into emg state variables
        self.emg_1_state = enveloppe_1
        self.emg_2_state = enveloppe_2

        return


# Pins class: Defines all relevant pin names for connections on the board
class Pins(object):
    # POTMETER_1 = "A0"           # Potmeter
    # POTMETER_2 = "A1"

    ## EMG PINS
    EMG_1 = "A0"
    EMG_2 = "A1"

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

    ## Ticker frequency
    ticker_frequency = 100  # Hz

    ## Calibration time
    calibration_time = 0.5  # Minutes
