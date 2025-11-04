import math


class Controller(object):
    # Initialize
    def __init__(self, gain):
        self.gain = gain  # Simple proportional gain, not yet used in rest of code
        return

    # Step function
    def step(self, ref):  # ref is potmeter value
        self.direction = round(ref)  # direction is 0 if ref is negative, 1 if ref is positive
        self.pwm = abs(ref - 0.5) * 2  # Map ref so that when potmeter value is 0.5, pwm = 0 (V-shaped function)
        return self.direction, self.pwm


class PIDController(object):
    # Initialize
    def __init__(self, t_step, p_gain, i_gain, d_gain):

        self.t_step = t_step  # Time step (1/ticker_frequency)

        self.p_gain = p_gain  # Proportional gain constant
        self.i_gain = i_gain  # Integral gain constant
        self.d_gain = d_gain  # Derivative gain constant

        # Define starting values for integral and previous error (both 0)
        self.integral = 0
        self.prev_error = 0
        return

    # Step function
    def step(self, error):
        # Proportional part of PID
        P = self.p_gain * abs(error)

        # Integral part of PID
        if self.t_step > 0:
            self.integral += abs(error) * self.t_step
            # Limit integral term to prevent windup
            self.integral = max(min(self.integral, 10), -10)
        I = self.i_gain * self.integral

        # Derivative Part of PID
        derivative = (abs(error) - self.prev_error) / self.t_step if self.t_step > 0 else 0
        D = self.d_gain * derivative

        # Total control signal (sum of PID values)
        self.control_signal = P + I + D

        # Save current error as previous error for next iteration of step function
        self.prev_error = abs(error)

        # Determine direction from sign of control signal
        if error <0:
            direction = 1
        else:
            direction = 0

        # PWM is the magnitude of control signal capped between 0 and 1
        pwm = min(abs(self.control_signal), 1)
        if pwm > 0.5:
            pwm = 0.5

        return direction, pwm


class PIDController_vel(object):
    # Initialize
    def __init__(self, t_step, p_gain, i_gain, d_gain, M_eff, B_eff):

        self.t_step = t_step  # Time step (1/ticker_frequency)

        self.p_gain = p_gain  # Proportional gain constant
        self.i_gain = i_gain  # Integral gain constant
        self.d_gain = d_gain  # Derivative gain constant

        self.M_eff = M_eff
        self.B_eff = B_eff

        # Define starting values for integral and previous error (both 0)
        self.integral = 0
        self.prev_error = 0
        self.prev_velocity = 0
        return

    # Step function
    def step(self, error, velocity):

        #### FEEDBACK ######
        # Proportional part of PID`
        P = self.p_gain * abs(error)

        # Integral part of PID
        if self.t_step > 0:
            self.integral += abs(error) * self.t_step
            # Limit integral term to prevent windup
            self.integral = max(min(self.integral, 10), -10)
        I = self.i_gain * self.integral

        # Derivative Part of PID
        derivative = (abs(error) - self.prev_error) / self.t_step if self.t_step > 0 else 0
        D = self.d_gain * derivative

        # Total control signal (sum of PID values)
        self.control_signal_fb = P + I + D

        #### FEEDFORWARD #####

        acceleration = (velocity - self.prev_velocity) / self.t_step
        self.control_signal_ff =  0.36752*(self.M_eff*acceleration + self.B_eff*velocity)

        self.control_signal = (self.control_signal_fb + self.control_signal_ff)

        # Save current error as previous error for next iteration of step function
        self.prev_error = abs(error)
        self.prev_velocity = velocity
        # Determine direction from sign of control signal
        if error < 0:
            direction = 1
        else:
            direction = 0

        # PWM is the magnitude of control signal capped between 0 and 1
        pwm = min(abs(self.control_signal), 1)
        if pwm > 0.5:
            pwm = 0.5

        return direction, pwm