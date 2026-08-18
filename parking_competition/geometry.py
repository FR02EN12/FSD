from dataclasses import dataclass
import math
from typing import List


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_from_yaw(yaw: float):
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


def cubic_parking_path(
    start: Pose2D,
    goal: Pose2D,
    reverse: bool,
    control_distance: float,
    samples: int,
) -> List[Pose2D]:
    """Create a heading-constrained cubic Bezier parking path."""
    if samples < 2:
        raise ValueError('samples must be at least 2')
    if control_distance <= 0.0:
        raise ValueError('control_distance must be positive')

    direction_offset = math.pi if reverse else 0.0
    start_travel_yaw = start.yaw + direction_offset
    goal_travel_yaw = goal.yaw + direction_offset
    p0 = (start.x, start.y)
    p1 = (
        start.x + control_distance * math.cos(start_travel_yaw),
        start.y + control_distance * math.sin(start_travel_yaw),
    )
    p3 = (goal.x, goal.y)
    p2 = (
        goal.x - control_distance * math.cos(goal_travel_yaw),
        goal.y - control_distance * math.sin(goal_travel_yaw),
    )

    result = []
    for index in range(samples):
        t = index / (samples - 1)
        u = 1.0 - t
        x = (
            u ** 3 * p0[0]
            + 3.0 * u * u * t * p1[0]
            + 3.0 * u * t * t * p2[0]
            + t ** 3 * p3[0]
        )
        y = (
            u ** 3 * p0[1]
            + 3.0 * u * u * t * p1[1]
            + 3.0 * u * t * t * p2[1]
            + t ** 3 * p3[1]
        )
        dx = (
            3.0 * u * u * (p1[0] - p0[0])
            + 6.0 * u * t * (p2[0] - p1[0])
            + 3.0 * t * t * (p3[0] - p2[0])
        )
        dy = (
            3.0 * u * u * (p1[1] - p0[1])
            + 6.0 * u * t * (p2[1] - p1[1])
            + 3.0 * t * t * (p3[1] - p2[1])
        )
        travel_yaw = math.atan2(dy, dx)
        body_yaw = travel_yaw + direction_offset
        result.append(Pose2D(x, y, normalize_angle(body_yaw)))

    result[0] = start
    result[-1] = goal
    return result
