from state_machine import StateMachine
from biorobotics import Ticker
from machine import Pin
from status import Pins

Pin('D13', Pin.OUT).value(1) #Set water pump pin high to make it active low. Ensures water pump is only on when needed.

# Create state machine object
sm = StateMachine()



# Run step function of sm (state machine) every time ticker ticks (100 Hz)

def callback_function():
    sm.step()
    return


# Initialize and start ticker
ticker = Ticker(1, Pins.ticker_frequency, callback_function)
ticker.start()

