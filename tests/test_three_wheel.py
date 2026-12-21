import math
import unittest
from kinematics.three_wheel import ThreeWheelKinematics


class TestThreeWheelKinematics(unittest.TestCase):
    def setUp(self):
        self.k = ThreeWheelKinematics(wheel_radius=0.05, robot_radius=0.15)

    def assertAllClose(self, a, b, tol=1e-9):
        for x, y in zip(a, b):
            self.assertAlmostEqual(x, y, delta=tol)

    def test_zero_velocity(self):
        self.assertAllClose(self.k.inverse(0, 0, 0), (0, 0, 0))

    def test_pure_rotation_all_wheels_equal(self):
        w = self.k.inverse(0, 0, 2.0)
        expected = 0.15 * 2.0 / 0.05
        self.assertAllClose(w, (expected,) * 3)

    def test_forward_motion(self):
        w = self.k.inverse(1.0, 0, 0)
        s = math.sin(math.radians(60)) / 0.05
        self.assertAllClose(w, (-s, 0.0, s))

    def test_translation_sums_to_zero(self):
        w = self.k.inverse(0.7, -0.3, 0)
        self.assertAlmostEqual(sum(w), 0.0)

    def test_forward_inverse_roundtrip(self):
        w = self.k.inverse(0.4, -0.2, 1.1)
        self.assertAllClose(self.k.forward(*w), (0.4, -0.2, 1.1))

    def test_global_frame_rotated_90(self):
        # Heading 90 deg: dunia +x = robot -y
        wg = self.k.inverse_global(1.0, 0, 0, math.pi / 2)
        wl = self.k.inverse(0, -1.0, 0)
        self.assertAllClose(wg, wl)

    def test_normalize_speeds(self):
        out = ThreeWheelKinematics.normalize_speeds((10, -20, 5), 10)
        self.assertAllClose(out, (5, -10, 2.5))

    def test_normalize_no_change_within_limit(self):
        out = ThreeWheelKinematics.normalize_speeds((1, -2, 3), 10)
        self.assertAllClose(out, (1, -2, 3))

    def test_invalid_parameters(self):
        with self.assertRaises(ValueError):
            ThreeWheelKinematics(0, 0.15)
        with self.assertRaises(ValueError):
            ThreeWheelKinematics(0.05, -1)
        with self.assertRaises(ValueError):
            ThreeWheelKinematics(0.05, 0.15, (0, 120))

    def test_singular_configuration(self):
        k = ThreeWheelKinematics(0.05, 0.15, (0, 0, 0))
        with self.assertRaises(ValueError):
            k.forward(1, 1, 1)


if __name__ == "__main__":
    unittest.main()
