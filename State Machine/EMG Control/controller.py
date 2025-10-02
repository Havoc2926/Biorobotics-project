class Controller(object):
    # Initialize
    def __init__(self,gain):
        self.gain = gain        # Simple proportional gain, not yet used in rest of code
        return
    
    # Step function
    def step(self,ref):                     # ref is potmeter value
        ref = ref*3
        self.direction = round(ref)         # direction is 0 if ref is negative, 1 if ref is positive
        self.pwm = abs(ref-0.5)*2           # Map ref so that when potmeter value is 0.5, pwm = 0 (V-shaped function)
        return self.direction, self.pwm