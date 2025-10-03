import math

class Controller(object):
    # Initialize
    def __init__(self,gain):
        self.gain = gain        # Simple proportional gain, not yet used in rest of code
        return
    
    # Step function
    def step(self,ref):                     # ref is potmeter value
        self.direction = round(ref)         # direction is 0 if ref is negative, 1 if ref is positive
        self.pwm = abs(ref-0.5)*2           # Map ref so that when potmeter value is 0.5, pwm = 0 (V-shaped function)
        return self.direction, self.pwm
    

class PIDController(object):
    def __init__(self,t_step,p_gain,i_gain,d_gain):
        
        self.t_step = t_step

        self.p_gain = p_gain
        self.i_gain = i_gain
        self.d_gain = d_gain
        self.integral = 0
        self.prev_error = 0

        return
    
    def step(self, error):
        # PID terms
        P = self.p_gain * error

        if self.t_step > 0:
            self.integral += error * self.t_step
        I = self.i_gain * self.integral

        derivative = (error - self.prev_error) / self.t_step if self.t_step > 0 else 0
        D = self.d_gain * derivative

        # Total control signal
        self.control_signal = P + I + D
        self.prev_error = error

        # Determine direction from sign of control signal
        if self.control_signal >= 0:
            direction = 0
        else:
            direction = 1

        # PWM is magnitude, clamped between 0 and 1
        pwm = min(abs(self.control_signal), 1)

        return direction, pwm