from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[1]


class XycarConfigurationTest(unittest.TestCase):
    def test_hardware_topics_and_measured_constants(self):
        config = (ROOT / 'config' / 'xycar_hardware.yaml').read_text(
            encoding='ascii'
        )
        self.assertIn('port: /dev/ttyLIDAR', config)
        self.assertIn('port: /dev/ttyIMU', config)
        self.assertIn('motor_topic: /xycar_motor', config)
        self.assertIn('vesc_topic: /vesc/state', config)
        self.assertIn('erpm_per_ms: 4614.0', config)
        self.assertIn('cmd_to_ms: 0.08', config)
        self.assertIn('legacy_quaternion_order: true', config)

    def test_ackermann_navigation_plugins(self):
        config = (ROOT / 'config' / 'nav2_params.yaml').read_text(
            encoding='ascii'
        )
        self.assertIn('SmacPlannerHybrid', config)
        self.assertIn('RegulatedPurePursuitController', config)
        self.assertIn('use_rotate_to_heading: false', config)
        self.assertNotIn('DWBLocalPlanner', config)

    def test_hardware_entry_points_are_installed(self):
        setup_text = (ROOT / 'setup.py').read_text(encoding='ascii')
        self.assertIn('xycar_motor_bridge =', setup_text)
        self.assertIn('xycar_odometry =', setup_text)


if __name__ == '__main__':
    unittest.main()
