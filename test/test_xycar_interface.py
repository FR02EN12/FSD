import math
import unittest

from parking_competition.xycar_interface import quaternion_yaw
from parking_competition.xycar_interface import twist_to_logical_steering
from parking_competition.xycar_interface import XycarCarInterface


NO_SLEW = {
    'slew_angle_per_tick': 1e9,
    'slew_speed_per_tick': 1e9,
}


class XycarInterfaceTest(unittest.TestCase):
    def test_measured_steering_trim_and_limits(self):
        interface = XycarCarInterface(NO_SLEW)
        self.assertAlmostEqual(interface.to_motor(0.0, 0.0)[0], -20.0)
        interface.reset()
        self.assertAlmostEqual(interface.to_motor(-1000.0, 0.0)[0], -52.0)
        interface.reset()
        self.assertAlmostEqual(interface.to_motor(1000.0, 0.0)[0], 42.0)

    def test_reverse_deadzone_and_unit_conversion(self):
        interface = XycarCarInterface(NO_SLEW)
        self.assertAlmostEqual(interface.to_motor(0.0, -3.0)[1], -4.0)
        self.assertAlmostEqual(interface.cmd_to_ms(5.0), 0.4)
        self.assertAlmostEqual(interface.ms_to_cmd(-0.4), -5.0)

    def test_speed_slew_starts_from_zero(self):
        interface = XycarCarInterface()
        self.assertAlmostEqual(interface.to_motor(0.0, 10.0)[1], 1.5)
        self.assertAlmostEqual(interface.to_motor(0.0, 10.0)[1], 3.0)

    def test_ackermann_steering_sign_forward_and_reverse(self):
        forward = twist_to_logical_steering(
            0.4,
            0.4,
            wheelbase_m=0.26,
            max_steering_rad=0.45,
        )
        reverse = twist_to_logical_steering(
            -0.4,
            0.4,
            wheelbase_m=0.26,
            max_steering_rad=0.45,
        )
        self.assertLess(forward, 0.0)
        self.assertGreater(reverse, 0.0)

    def test_ackermann_rejects_pure_rotation(self):
        with self.assertRaises(ValueError):
            twist_to_logical_steering(
                0.0,
                0.5,
                wheelbase_m=0.26,
                max_steering_rad=0.45,
            )

    def test_legacy_xycar_quaternion_order(self):
        yaw = 1.2
        standard_z = math.sin(0.5 * yaw)
        standard_w = math.cos(0.5 * yaw)
        decoded = quaternion_yaw(
            standard_w,
            0.0,
            0.0,
            standard_z,
            legacy_xycar_order=True,
        )
        self.assertAlmostEqual(decoded, yaw)


if __name__ == '__main__':
    unittest.main()
