import unittest

from parking_competition.geometry import Pose2D
from parking_competition.mission_plan import build_mission_steps


class MissionPlanTest(unittest.TestCase):
    def setUp(self):
        self.start = Pose2D(1.8, 0.9, 3.14)
        self.zone_a = Pose2D(0.0, 4.2, 0.0)
        self.a_entry = Pose2D(0.9, 4.2, 0.0)
        self.zone_b = Pose2D(2.1, 3.3, -1.57)
        self.b_entry = Pose2D(2.75, 2.55, -1.57)
        self.steps = build_mission_steps(
            self.start,
            self.zone_a,
            self.a_entry,
            self.zone_b,
            self.b_entry,
            nav_timeout=120.0,
            parking_timeout=60.0,
            parking_hold=2.0,
            a_control=0.35,
            b_control=0.45,
        )

    def test_competition_order_is_preserved(self):
        self.assertEqual(
            [step.name for step in self.steps],
            [
                'NAV_TO_A_ENTRY',
                'PARK_A_REVERSE',
                'HOLD_A',
                'EXIT_A_FORWARD',
                'NAV_TO_B_ENTRY',
                'PARK_B_PARALLEL_REVERSE',
                'HOLD_B',
                'EXIT_B_FORWARD',
                'RETURN_TO_START',
            ],
        )

    def test_parking_directions_and_targets_are_preserved(self):
        park_a = self.steps[1]
        exit_a = self.steps[3]
        park_b = self.steps[5]
        exit_b = self.steps[7]
        self.assertTrue(park_a.reverse)
        self.assertEqual(park_a.target, self.zone_a)
        self.assertFalse(exit_a.reverse)
        self.assertEqual(exit_a.target, self.a_entry)
        self.assertTrue(park_b.reverse)
        self.assertEqual(park_b.target, self.zone_b)
        self.assertFalse(exit_b.reverse)
        self.assertEqual(exit_b.target, self.b_entry)


if __name__ == '__main__':
    unittest.main()
