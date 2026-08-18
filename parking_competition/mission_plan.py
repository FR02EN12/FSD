"""Declarative start-A-B-start parking mission plan."""

from dataclasses import dataclass
from typing import List
from typing import Optional

from parking_competition.geometry import Pose2D


@dataclass(frozen=True)
class MissionStep:
    kind: str
    name: str
    timeout_sec: float
    target: Optional[Pose2D] = None
    start: Optional[Pose2D] = None
    reverse: bool = False
    control_distance: float = 0.4
    hold_sec: float = 0.0


def build_mission_steps(
    start: Pose2D,
    zone_a: Pose2D,
    a_entry: Pose2D,
    zone_b: Pose2D,
    b_entry: Pose2D,
    nav_timeout: float,
    parking_timeout: float,
    parking_hold: float,
    a_control: float,
    b_control: float,
) -> List[MissionStep]:
    def park(
        name: str,
        path_start: Pose2D,
        target: Pose2D,
        reverse: bool,
        control_distance: float,
    ) -> MissionStep:
        return MissionStep(
            'PARK',
            name,
            parking_timeout,
            target=target,
            start=path_start,
            reverse=reverse,
            control_distance=control_distance,
        )

    def hold(name: str) -> MissionStep:
        return MissionStep(
            'HOLD',
            name,
            parking_hold + 5.0,
            hold_sec=parking_hold,
        )

    return [
        MissionStep('NAV', 'NAV_TO_A_ENTRY', nav_timeout, target=a_entry),
        park('PARK_A_REVERSE', a_entry, zone_a, True, a_control),
        hold('HOLD_A'),
        park('EXIT_A_FORWARD', zone_a, a_entry, False, a_control),
        MissionStep('NAV', 'NAV_TO_B_ENTRY', nav_timeout, target=b_entry),
        park('PARK_B_PARALLEL_REVERSE', b_entry, zone_b, True, b_control),
        hold('HOLD_B'),
        park('EXIT_B_FORWARD', zone_b, b_entry, False, b_control),
        MissionStep('NAV', 'RETURN_TO_START', nav_timeout, target=start),
    ]
