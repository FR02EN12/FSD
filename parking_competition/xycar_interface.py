"""Pure-Python conversions for the Xycar motor and IMU interfaces."""

import math
from typing import Dict
from typing import Optional
from typing import Tuple

from parking_competition.geometry import clamp


DEFAULT_MOTOR_CONFIG = {
    # Measured Xycar values from track_drive/config/car.yaml.
    'steer_trim': -20.0,
    'steer_scale': 0.42,
    'steer_limit_left': -32.0,
    'steer_limit_right': 62.0,
    'slew_angle_per_tick': 8.0,
    'slew_speed_per_tick': 1.5,
    'speed_deadzone': 4.0,
    'allow_reverse': True,
    'cmd_to_ms': 0.08,
}


def quaternion_yaw(
    qx: float,
    qy: float,
    qz: float,
    qw: float,
    legacy_xycar_order: bool = False,
) -> float:
    """Return yaw, compensating for the legacy xycar_imu field ordering."""
    if legacy_xycar_order:
        # transforms3d returns (w, x, y, z), but xycar_imu writes that tuple
        # into message fields (x, y, z, w).
        qw, qx, qy, qz = qx, qy, qz, qw
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def twist_to_logical_steering(
    linear_mps: float,
    angular_rps: float,
    wheelbase_m: float,
    max_steering_rad: float,
    steering_sign: float = -1.0,
    logical_steer_at_max: float = 100.0,
    minimum_linear_mps: float = 0.02,
) -> float:
    """Convert a planar Twist to the logical Xycar steering scale."""
    if wheelbase_m <= 0.0 or max_steering_rad <= 0.0:
        raise ValueError('wheelbase and max steering angle must be positive')
    if abs(linear_mps) < minimum_linear_mps:
        if abs(angular_rps) < 1e-6:
            return 0.0
        raise ValueError('Ackermann steering cannot execute a pure rotation')

    steering_rad = math.atan(wheelbase_m * angular_rps / linear_mps)
    normalized = clamp(steering_rad / max_steering_rad, -1.0, 1.0)
    return steering_sign * logical_steer_at_max * normalized


class XycarCarInterface:
    """Map logical steering/speed commands to measured Xycar motor units."""

    def __init__(self, config: Optional[Dict] = None) -> None:
        config = config or {}
        self.steer_trim = float(
            config.get('steer_trim', DEFAULT_MOTOR_CONFIG['steer_trim'])
        )
        self.steer_scale = float(
            config.get('steer_scale', DEFAULT_MOTOR_CONFIG['steer_scale'])
        )
        self.steer_limit_left = float(
            config.get(
                'steer_limit_left',
                DEFAULT_MOTOR_CONFIG['steer_limit_left'],
            )
        )
        self.steer_limit_right = float(
            config.get(
                'steer_limit_right',
                DEFAULT_MOTOR_CONFIG['steer_limit_right'],
            )
        )
        self.slew_angle_per_tick = float(
            config.get(
                'slew_angle_per_tick',
                DEFAULT_MOTOR_CONFIG['slew_angle_per_tick'],
            )
        )
        self.slew_speed_per_tick = float(
            config.get(
                'slew_speed_per_tick',
                DEFAULT_MOTOR_CONFIG['slew_speed_per_tick'],
            )
        )
        self.speed_deadzone = float(
            config.get('speed_deadzone', DEFAULT_MOTOR_CONFIG['speed_deadzone'])
        )
        self.allow_reverse = bool(
            config.get('allow_reverse', DEFAULT_MOTOR_CONFIG['allow_reverse'])
        )
        self._cmd_to_ms = float(
            config.get('cmd_to_ms', DEFAULT_MOTOR_CONFIG['cmd_to_ms'])
        )
        if self._cmd_to_ms <= 0.0:
            raise ValueError('cmd_to_ms must be positive')
        self.reset()

    @property
    def last_angle_out(self) -> Optional[float]:
        return self._last_angle_out

    @property
    def last_speed_out(self) -> float:
        return self._last_speed_out

    def reset(self) -> None:
        self._last_angle_out: Optional[float] = None
        self._last_speed_out = 0.0

    def _snap_deadzone(self, value: float) -> float:
        magnitude = abs(value)
        if magnitude <= 0.0 or magnitude >= self.speed_deadzone:
            return value
        if magnitude >= 0.5 * self.speed_deadzone:
            return math.copysign(self.speed_deadzone, value)
        return 0.0

    def to_motor(self, angle_cmd: float, speed_cmd: float) -> Tuple[float, float]:
        angle_cmd = float(angle_cmd)
        speed_cmd = float(speed_cmd)
        if not math.isfinite(angle_cmd):
            angle_cmd = 0.0
        if not math.isfinite(speed_cmd):
            speed_cmd = 0.0

        relative_angle = clamp(
            angle_cmd * self.steer_scale,
            self.steer_limit_left,
            self.steer_limit_right,
        )
        angle_out = self.steer_trim + relative_angle
        if self._last_angle_out is not None:
            angle_out = clamp(
                angle_out,
                self._last_angle_out - self.slew_angle_per_tick,
                self._last_angle_out + self.slew_angle_per_tick,
            )

        speed_low = -100.0 if self.allow_reverse else 0.0
        target_speed = clamp(speed_cmd, speed_low, 100.0)
        target_speed = self._snap_deadzone(target_speed)
        speed_out = clamp(
            target_speed,
            self._last_speed_out - self.slew_speed_per_tick,
            self._last_speed_out + self.slew_speed_per_tick,
        )

        self._last_angle_out = float(angle_out)
        self._last_speed_out = float(speed_out)
        return self._last_angle_out, self._last_speed_out

    def cmd_to_ms(self, command: float) -> float:
        return float(command) * self._cmd_to_ms

    def ms_to_cmd(self, speed_mps: float) -> float:
        return float(speed_mps) / self._cmd_to_ms
