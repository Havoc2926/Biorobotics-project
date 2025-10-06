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


# calculate coefficients here:
# https://arachnoid.com/BiQuadDesigner/index.html
# Python biquad expects (a1, a2, b0, b1, b2)
HP_5 = biquad(-1.4190, 0.5533, 0.7431, -1.4861, 0.7431)
LP_5 = biquad(-1.9112, 0.9150, 9.4469*(10**(-4)), 0.0019, 9.4469*(10**(-4)))

# create array of multiple analog inputs
emgs = [AnalogIn('A0'),AnalogIn('A1')]
pc = SerialPC(4) #must match the number of pc.set() in loop()

enveloppeThreshold = 0.15

def loop():
    for i, (emg_pos, emg_neg) in enumerate(emgs):
        # differential signal
        EMGdiff = emg_pos.read() - emg_neg.read()

        # send raw differential value
        pc.set(i, EMGdiff)

        # high-pass filter
        HPfilteredEMG = HP_5.filter(EMGdiff)
        pc.set(i + len(emgs), HPfilteredEMG)

        # rectified
        rectified = abs(HPfilteredEMG)
        pc.set(i + 2*len(emgs), rectified)

        # envelope
        enveloppe = LP_5.filter(rectified)
        pc.set(i + 3*len(emgs), enveloppe)



        global debugString
        debugString = (
            f"EMG ch {i} diff: {EMGdiff} "
            f"HP: {HPfilteredEMG} rectified: {rectified} enveloppe: {enveloppe}"
        )

        if enveloppe > enveloppeThreshold:
            print("grip ch", i, "value:", enveloppe)

        pc.send()

def debugLoop():
    print(debugString)

ticker = Ticker(0, 300, loop, enable_gc=True) #timer (max 8), frequency in Hz, function to call, enable garbage collector
ticker.start()

tickerD = Ticker(1, 1, debugLoop, enable_gc=True) #timer (max 8), frequency in Hz, function to call, enable garbage collector
tickerD.start()

