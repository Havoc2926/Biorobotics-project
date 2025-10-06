# main.py -- put your code here!
from biorobotics import Ticker, AnalogIn, SerialPC

print('Starting EMG script...')

class biquad:
    def __init__(self, a1, a2, b0, b1, b2):
        self.a1 = a1
        self.a2 = a2
        self.b0 = b0
        self.b1 = b1
        self.b2 = b2
        self.w1 = 0.0
        self.w2 = 0.0

    def filter(self, x):
        y = float(self.b0*x + self.w1)
        self.w1 = float(self.b1*x - self.a1*y + self.w2)
        self.w2 = float(self.b2*x - self.a2*y)
        return y


# Filter coefficients
# From BiQuadDesigner (Python biquad expects order: a1, a2, b0, b1, b2)
HP_5 = biquad(-1.4190, 0.5533, 0.7431, -1.4861, 0.7431)  # High-pass 5 Hz
LP_5 = biquad(-1.9408, 0.9425, 4.2597e-4, 8.5194e-4, 4.2597e-4)  # Low-pass 5 Hz

# Single differential EMG input (A0+, A1-)
emg_pos = AnalogIn('A0')
emg_neg = AnalogIn('A1')

# Serial connection to PC
# You have 4 values per sample: raw, high-pass, rectified, envelope
pc = SerialPC(6)

# Envelope threshold for detection
enveloppeThreshold = 0.20


# Debug string buffer
debugString = ""

maxEnveloppe = 0
counter = 0
def loop():
    global debugString, maxEnveloppe, counter
    counter = counter + 1
    # 1️⃣ Differential signal
    EMGdiff = emg_pos.read() - emg_neg.read()

    

    pc.set(0, EMGdiff)

    # 2️⃣ High-pass filter
    HPfilteredEMG = HP_5.filter(EMGdiff)
    pc.set(1, HPfilteredEMG)

    # 3️⃣ Rectify
    rectified = abs(HPfilteredEMG)
    pc.set(2, rectified)

    # 4️⃣ Low-pass filter (envelope)
    enveloppe = LP_5.filter(rectified)

    if counter > 3000:
        counter = 0
        maxEnveloppe = 0
        
    if enveloppe > maxEnveloppe:
        maxEnveloppe = enveloppe
    
    enveloppe = enveloppe/maxEnveloppe

    pc.set(3, enveloppe)

    # Debug info
    debugString = (
        "EMG diff: {:.3f} ".format(EMGdiff)
        + "HP: {:.3f} ".format(HPfilteredEMG)
        + "rect: {:.3f} ".format(rectified)
        + "env: {:.3f}".format(enveloppe)
    )

    if enveloppe > enveloppeThreshold:
        print("Grip detected! Value:", enveloppe)


    pc.set(4, LP_5.filter(rectified))
    pc.set(5, maxEnveloppe)

    # Send data to PC
    pc.send()


def debugLoop():
    print(debugString)


# Ticker setup
# loop(): 300 Hz processing
ticker = Ticker(0, 300, loop, enable_gc=True)
ticker.start()

# debugLoop(): 1 Hz printing
tickerD = Ticker(1, 1, debugLoop, enable_gc=True)
tickerD.start()
