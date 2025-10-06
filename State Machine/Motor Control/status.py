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
        self.current_state = States.WAITING         # Starting state is waiting
        self.button_state = False                   # Starting button state is false
        
        # Define LEDS using pyb LED module
        self.leds = [
            LED(1),                                 # green
            LED(2),                                 # yellow
            LED(3)                                  # red
        ]
        
        self.blue_switch = Pin(Pins.BLUESWITCH)     # Define blue switch pin using Pins class attributes

        # self.potmeter_1 = AnalogIn(Pins.POTMETER_1)   # Define potmeter pin using Pins class attributes
        # self.potmeter_2 = AnalogIn(Pins.POTMETER_2)
        # self.potmeter_state_1 = 0                     # Initial potmeter state = 0
        # self.potmeter_state_2 = 0

        self.encoder_1 = Encoder(Pins.ENCODER_LEADING_1,Pins.ENCODER_FALLING_1)   # Define encoder counter using Pins class attributes
        self.encoder_2 = Encoder(Pins.ENCODER_LEADING_2,Pins.ENCODER_FALLING_2)
        
        self.serial = SerialPC(6)                   # Initialize serial printing


        # Initialize motor and controller
        self.motor_1 = Motor(pin_direction=Pins.DIRECTION_1,pin_pwm=Pins.MOTORPWM_1,pwm_frequency=100)
        self.controller_1 = PIDController(t_step=1/Pins.ticker_frequency, p_gain=1.5,i_gain=0.1,d_gain=0.1)

        self.motor_2 = Motor(pin_direction=Pins.DIRECTION_2,pin_pwm=Pins.MOTORPWM_2,pwm_frequency=100)
        self.controller_2 = PIDController(t_step=1/Pins.ticker_frequency, p_gain=1.5,i_gain=0.1,d_gain=0.1)

        # Initialize filters
        self.HP_5 = filter(-1.4190, 0.5533, 0.7431, -1.4861, 0.7431)  # High-pass 5 Hz
        self.LP_5 = filter(-1.9408, 0.9425, 4.2597e-4, 8.5194e-4, 4.2597e-4)  # Low-pass 5 Hz

        self.emg_pos = AnalogIn(Pins.EMG_POS)
        self.emg_neg = AnalogIn(Pins.EMG_NEG)
        self.emg_1_state = 0
        
        self.enveloppeThreshold = 0.20
        self.debugString = ""

        self.maxEnveloppe = 0.001
        self.counter = 0
        return
    
    # Update sensor function, executed every time step
    def update_sensors(self):


        self.button_state = self.blue_switch.value()    # Button state (0/1)


        # self.potmeter_state_1 = self.potmeter_1.read()      # Potmeter state (float between 0 and 1)
        # self.potmeter_state_2 = self.potmeter_2.read()

        
        self.counter = self.counter + 1
        # 1️⃣ Differential signal
        EMGdiff = self.emg_pos.read() - self.emg_neg.read()


        # 2️⃣ High-pass filter
        HPfilteredEMG = self.HP_5.filter(EMGdiff)

        # 3️⃣ Rectify
        rectified = abs(HPfilteredEMG)

        # 4️⃣ Low-pass filter (envelope)
        enveloppe = self.LP_5.filter(rectified)



        if self.counter > 300*60*3:
            self.counter = 0
            self.maxEnveloppe = 0.001

        if enveloppe > self.maxEnveloppe:
            self.maxEnveloppe = enveloppe
        
        enveloppe = enveloppe/self.maxEnveloppe
            
        self.emg_1_state = enveloppe
        return



# Pins class: Defines all relevant pin names for connections on the board
class Pins(object):
    # POTMETER_1 = "A0"           # Potmeter
    # POTMETER_2 = "A1"

    EMG_POS = "A0"
    EMG_NEG = "A1"

    BLUESWITCH = "C13"          # Blue switch

    #motor1
    MOTORPWM_1 = "D5"             # Motor PWM
    DIRECTION_1 = "D4"            # Motor direction
    ENCODER_LEADING_1 = "D11"     # Encoder leading pin
    ENCODER_FALLING_1 = "D12"     # Encoder falling pin

    #motor2
    MOTORPWM_2 = "D6"  # Motor PWM
    DIRECTION_2 = "D7"  # Motor direction
    ENCODER_LEADING_2 = "D0"  # Encoder leading pin
    ENCODER_FALLING_2 = "D1"  # Encoder falling pin

    ticker_frequency = 100
