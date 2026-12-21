class PIDController:
    def __init__(
        self,
        kp,
        ki,
        kd,
        setpoint,
        output_limits=(None, None)
    ):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.setpoint = setpoint

        self.previous_error = 0
        self.integral = 0

        self.min_output, self.max_output = output_limits

    def compute(self, measured_value, dt):
        if dt <= 0:
            raise ValueError("dt must be greater than zero")

        error = self.setpoint - measured_value

        derivative = (
            error - self.previous_error
        ) / dt

        candidate_integral = self.integral + error * dt

        candidate_output = (
            self.kp * error +
            self.ki * candidate_integral +
            self.kd * derivative
        )

        # Check output saturation
        saturated_high = (
            self.max_output is not None
            and candidate_output > self.max_output
        )

        saturated_low = (
            self.min_output is not None
            and candidate_output < self.min_output
        )

        # Conditional integration anti-windup
        if saturated_high and error > 0:
            pass
        elif saturated_low and error < 0:
            pass
        else:
            self.integral = candidate_integral

        # Calculate PID output
        output = (
            self.kp * error +
            self.ki * self.integral +
            self.kd * derivative
        )

        # Apply output limits
        if self.max_output is not None:
            output = min(output, self.max_output)

        if self.min_output is not None:
            output = max(output, self.min_output)

        self.previous_error = error

        return output
