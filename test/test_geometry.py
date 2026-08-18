import math
import unittest

from parking_competition.geometry import cubic_parking_path
from parking_competition.geometry import normalize_angle
from parking_competition.geometry import Pose2D


class GeometryTest(unittest.TestCase):
    def test_normalize_angle(self):
        self.assertAlmostEqual(normalize_angle(3.0 * math.pi), math.pi)
        self.assertAlmostEqual(normalize_angle(-3.0 * math.pi), -math.pi)

    def test_a_reverse_path_is_straight(self):
        start = Pose2D(0.9, 4.2, 0.0)
        goal = Pose2D(0.0, 4.2, 0.0)
        path = cubic_parking_path(start, goal, True, 0.35, 31)
        self.assertEqual(path[0], start)
        self.assertEqual(path[-1], goal)
        self.assertTrue(all(abs(p.y - 4.2) < 1e-9 for p in path))

    def test_b_reverse_path_is_s_curve(self):
        start = Pose2D(2.75, 2.55, -1.57)
        goal = Pose2D(2.1, 3.3, -1.57)
        path = cubic_parking_path(start, goal, True, 0.45, 61)
        self.assertEqual(path[0], start)
        self.assertEqual(path[-1], goal)
        self.assertTrue(all(2.1 <= p.x <= 2.75 for p in path))
        self.assertTrue(all(2.55 <= p.y <= 3.3 for p in path))


if __name__ == '__main__':
    unittest.main()
