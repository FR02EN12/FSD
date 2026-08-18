import math
from pathlib import Path
import unittest

from parking_competition.geometry import cubic_parking_path
from parking_competition.geometry import Pose2D


ROOT = Path(__file__).resolve().parents[1]
ORIGIN_X = -2.15
ORIGIN_Y = -1.05
RESOLUTION = 0.05


def read_pgm(path):
    with path.open('rb') as stream:
        if stream.readline().strip() != b'P5':
            raise ValueError('Expected binary P5 PGM')
        line = stream.readline()
        while line.startswith(b'#'):
            line = stream.readline()
        width, height = (int(value) for value in line.split())
        maximum = int(stream.readline())
        pixels = stream.read()
    return width, height, maximum, pixels


class MapAssetTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.width, cls.height, cls.maximum, cls.pixels = read_pgm(
            ROOT / 'parking_map.pgm'
        )

    def pixel_value(self, x, y):
        column = math.floor((x - ORIGIN_X) / RESOLUTION)
        row = self.height - 1 - math.floor((y - ORIGIN_Y) / RESOLUTION)
        self.assertTrue(0 <= column < self.width)
        self.assertTrue(0 <= row < self.height)
        return self.pixels[row * self.width + column]

    def assert_footprint_free(self, path):
        length = 0.70
        width = 0.30
        for pose in path:
            cosine = math.cos(pose.yaw)
            sine = math.sin(pose.yaw)
            for local_x in (-length / 2.0, 0.0, length / 2.0):
                for local_y in (-width / 2.0, 0.0, width / 2.0):
                    x = pose.x + cosine * local_x - sine * local_y
                    y = pose.y + sine * local_x + cosine * local_y
                    self.assertGreater(self.pixel_value(x, y), 200)

    def test_map_metadata(self):
        yaml_text = (ROOT / 'parking_map.yaml').read_text(encoding='ascii')
        self.assertIn('resolution: 0.05', yaml_text)
        self.assertIn('origin: [-2.15, -1.05, 0]', yaml_text)
        self.assertEqual((self.width, self.height, self.maximum), (143, 149, 255))

    def test_required_poses_are_free(self):
        poses = [(1.8, 0.9), (0.0, 4.2), (2.1, 3.3)]
        for x, y in poses:
            self.assertGreater(self.pixel_value(x, y), 200)

    def test_a_and_b_parking_footprints_are_free(self):
        a_path = cubic_parking_path(
            Pose2D(0.9, 4.2, 0.0),
            Pose2D(0.0, 4.2, 0.0),
            True,
            0.35,
            61,
        )
        b_path = cubic_parking_path(
            Pose2D(2.75, 2.55, -1.57),
            Pose2D(2.1, 3.3, -1.57),
            True,
            0.45,
            61,
        )
        self.assert_footprint_free(a_path)
        self.assert_footprint_free(b_path)


if __name__ == '__main__':
    unittest.main()
