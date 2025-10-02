from state_machine import StateMachine
from biorobotics import Ticker, AnalogIn, SerialPC
from biquad import biquad
from status import Pins

# Create state machine object
sm = StateMachine()
ticker_frequency = 100


# create array of multiple analog inputs

pc = SerialPC(4) #must match the number of pc.set() in loop()
enveloppeThreshold = 0.15



# Run step function of sm (state machine) every time ticker ticks (100 Hz)
def callback_function():
    sm.step()



    return


# Initialize and start ticker
ticker = Ticker(1, ticker_frequency, callback_function, enable_gc=True)
ticker.start()