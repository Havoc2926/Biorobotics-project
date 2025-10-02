# Import modules/classes
from machine import Pin
from pyb import LED
from pyb import Switch
from biorobotics import AnalogIn
from biorobotics import SerialPC
from motor import Motor
from controller import Controller
from biquad import biquad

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

        # self.potmeter = AnalogIn(Pins.POTMETER_1)   # Define potmeter pin using Pins class attributes
        # self.potmeter_state = 0                     # Initial potmeter state = 0

        self.emgs = [AnalogIn(Pins.EMG_INPUT)]
        
        self.HP_5 = biquad(-1.85212723, 0.86232927, 0.92861412, -1.85722825, 0.92861412)
        self.LP_5 = biquad(-1.85212723, 0.86232927, 0.00255051, 0.00510102, 0.00255051)


        self.serial = SerialPC(1)                   # Initialize serial printing


        # Initialize motor and controller
        self.motor = Motor(pin_direction=Pins.DIRECTION,pin_pwm=Pins.MOTORPWM,pwm_frequency=100)
        self.controller = Controller(gain=1)
        return
    
    # Update sensor function, executed every time step
    def update_sensors(self):
        self.button_state = self.blue_switch.value()    # Button state (0/1)
        # self.potmeter_state = self.potmeter.read()      # Potmeter state (float between 0 and 1)

        # loop trough multiple analog inputs
        for i, emg in enumerate(self.emgs):
            self.EMGvalue = emg.read()
            self.serial.set(i, self.EMGvalue) #send the raw data to the pc          
            #add filtered copies of the emg signals to the pc output
            self.HPfilteredEMG = (1*self.HP_5.filter(self.EMGvalue))
            self.serial.set(i+len(self.emgs), self.HPfilteredEMG) # send high pass filtered EMG to PC   
            self.serial.set(i+(2*len(self.emgs)), abs(self.HPfilteredEMG)) # rectified EMG  
            enveloppe = self.LP_5.filter(abs(self.HPfilteredEMG)) # enveloppe
            self.serial.set(i+(3*len(self.emgs)), enveloppe)          # send enveloppe to PC     
            self.serial.send()
        
        return



# Pins class: Defines all relevant pin names for connections on the board
class Pins(object):
    EMG_INPUT = "A0"           # Potmeter
    BLUESWITCH = "C13"          # Blue switch
    MOTORPWM = "D5"             # Motor PWM
    DIRECTION = "D4"            # Motor direction

