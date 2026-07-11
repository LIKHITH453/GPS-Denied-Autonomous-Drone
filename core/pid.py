class PID:
    def __init__(self, kp, ki, kd, int_max=5.0, out_max=10.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.int_max = int_max
        self.out_max = out_max
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.prev_error = 0.0
        self.prev_output = 0.0

    def reset_all(self):
        self.reset()

    def compute(self, error, dt):
        if dt <= 0:
            return 0.0
        self.integral += error * dt
        self.integral = max(-self.int_max, min(self.int_max, self.integral))
        derivative = (error - self.prev_error) / dt
        output = self.kp * error + self.ki * self.integral + self.kd * derivative
        output = max(-self.out_max, min(self.out_max, output))
        self.prev_error = error
        self.prev_output = output
        return output
