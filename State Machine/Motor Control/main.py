from state_machine import StateMachine
from biorobotics import Ticker



# Create state machine object
sm = StateMachine()
ticker_frequency = 100


# Run step function of sm (state machine) every time ticker ticks (100 Hz)
def callback_function():
    sm.step()
    return


# Initialize and start ticker
ticker = Ticker(1, ticker_frequency, callback_function)
ticker.start()