import unittest
from pid_controller.pid import PIDController


class TestPIDController(unittest.TestCase):
    def test_proportional_control(self):
        pid = PIDController(
            kp=2.0,
            ki=0.0,
            kd=0.0,
            setpoint=10
        )
        output = pid.compute(measured_value=7, dt=1)
        self.assertEqual(output, 6.0)

    def test_integral_control(self):
        pid = PIDController(
            kp=0.0,
            ki=1.0,
            kd=0.0,
            setpoint=10
        )
        output = pid.compute(measured_value=8, dt=0.5)
        self.assertEqual(output, 1.0)

    def test_derivative_control(self):
        pid = PIDController(
            kp=0.0,
            ki=0.0,
            kd=1.0,
            setpoint=10
        )
        output = pid.compute(measured_value=6, dt=2)
        self.assertEqual(output, 2.0)

    def test_zero_error(self):
        pid = PIDController(
            kp=2.0,
            ki=1.0,
            kd=0.5,
            setpoint=10
        )
        output = pid.compute(measured_value=10, dt=1)
        self.assertEqual(output, 0.0)

    def test_output_upper_limit(self):
        pid = PIDController(
            kp=10.0,
            ki=1.0,
            kd=0.0,
            setpoint=100,
            output_limits=(0, 100)
        )
        output = pid.compute(measured_value=0, dt=1)
        self.assertEqual(output, 100)

    def test_anti_windup_upper_limit(self):
        pid = PIDController(
            kp=10.0,
            ki=1.0,
            kd=0.0,
            setpoint=100,
            output_limits=(0, 100)
        )
        pid.compute(measured_value=0, dt=1)
        self.assertEqual(pid.integral, 0)

    def test_anti_windup_allows_recovery(self):
        pid = PIDController(
            kp=10.0,
            ki=1.0,
            kd=0.0,
            setpoint=100,
            output_limits=(0, 100)
        )
        pid.compute(measured_value=0, dt=1)
        output = pid.compute(measured_value=95, dt=1)
        self.assertLessEqual(output, 100)
        self.assertEqual(output, 55.0)
        self.assertEqual(pid.integral, 5)


if __name__ == "__main__":
    unittest.main()
