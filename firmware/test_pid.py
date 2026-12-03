import unittest
from pid import PIDController

class TestPIDController(unittest.TestCase):
    def test_output_saturation(self):
        pid = PIDController(kp=10.0, ki=0.0, kd=0.0, out_min=-50.0, out_max=50.0)
        output = pid.compute(setpoint=100.0, measured=0.0, dt=0.1)
        self.assertEqual(output, 50.0)

    def test_anti_windup(self):
        pid = PIDController(kp=0.0, ki=10.0, kd=0.0, integral_limit=5.0)
        for _ in range(20):
            pid.compute(setpoint=100.0, measured=0.0, dt=0.1)
        self.assertLessEqual(pid.integral, 5.0)

if __name__ == "__main__":
    unittest.main()
