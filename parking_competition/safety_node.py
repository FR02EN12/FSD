import math
from typing import Optional

from geometry_msgs.msg import Twist
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from std_msgs.msg import Int32MultiArray
from std_msgs.msg import String

from parking_competition.geometry import clamp
from parking_competition.ros_utils import json_message
from parking_competition.ros_utils import ParkingNode
from parking_competition.ros_utils import run_node


class SafetyNode(ParkingNode):
    def __init__(self) -> None:
        super().__init__('parking_safety')
        self.declare_parameter('control_hz', 20.0)
        self.declare_parameter('input_cmd_topic', '/cmd_vel_selected')
        self.declare_parameter('output_cmd_topic', '/cmd_vel')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('emergency_stop_topic', '/parking/emergency_stop')
        self.declare_parameter('status_topic', '/parking/safety_status')
        self.declare_parameter('command_timeout_sec', 0.5)
        self.declare_parameter('scan_timeout_sec', 0.5)
        self.declare_parameter('require_scan', True)
        self.declare_parameter('use_ultrasonic', True)
        self.declare_parameter('require_ultrasonic', False)
        self.declare_parameter('ultrasonic_topic', '/xycar_ultrasonic')
        self.declare_parameter('ultrasonic_timeout_sec', 0.5)
        self.declare_parameter('ultrasonic_front_indices', [1, 2, 3])
        self.declare_parameter('ultrasonic_rear_indices', [5, 6, 7])
        self.declare_parameter('ultrasonic_front_stop_cm', 25)
        self.declare_parameter('ultrasonic_rear_stop_cm', 18)
        self.declare_parameter('scan_yaw_offset_rad', 0.0)
        self.declare_parameter('corridor_half_width_m', 0.20)
        self.declare_parameter('front_stop_distance_m', 0.20)
        self.declare_parameter('rear_stop_distance_m', 0.14)
        self.declare_parameter('rotation_stop_radius_m', 0.40)
        self.declare_parameter('min_obstacle_points', 2)
        self.declare_parameter('max_linear_speed_mps', 0.15)
        self.declare_parameter('max_angular_speed_rps', 0.8)
        self.declare_parameter('max_linear_accel_mps2', 0.25)
        self.declare_parameter('max_angular_accel_rps2', 1.5)

        self.control_hz = float(self.get_parameter('control_hz').value)
        self.command_timeout = float(self.get_parameter('command_timeout_sec').value)
        self.scan_timeout = float(self.get_parameter('scan_timeout_sec').value)
        self.require_scan = bool(self.get_parameter('require_scan').value)
        self.use_ultrasonic = bool(
            self.get_parameter('use_ultrasonic').value
        )
        self.require_ultrasonic = bool(
            self.get_parameter('require_ultrasonic').value
        )
        self.ultrasonic_timeout = float(
            self.get_parameter('ultrasonic_timeout_sec').value
        )
        self.ultrasonic_front_indices = [
            int(value)
            for value in self.get_parameter('ultrasonic_front_indices').value
        ]
        self.ultrasonic_rear_indices = [
            int(value)
            for value in self.get_parameter('ultrasonic_rear_indices').value
        ]
        self.ultrasonic_front_stop = int(
            self.get_parameter('ultrasonic_front_stop_cm').value
        )
        self.ultrasonic_rear_stop = int(
            self.get_parameter('ultrasonic_rear_stop_cm').value
        )
        self.scan_yaw_offset = float(self.get_parameter('scan_yaw_offset_rad').value)
        self.corridor_half_width = float(
            self.get_parameter('corridor_half_width_m').value
        )
        self.front_stop_distance = float(
            self.get_parameter('front_stop_distance_m').value
        )
        self.rear_stop_distance = float(
            self.get_parameter('rear_stop_distance_m').value
        )
        self.rotation_stop_radius = float(
            self.get_parameter('rotation_stop_radius_m').value
        )
        self.min_obstacle_points = int(self.get_parameter('min_obstacle_points').value)
        self.max_linear_speed = float(
            self.get_parameter('max_linear_speed_mps').value
        )
        self.max_angular_speed = float(
            self.get_parameter('max_angular_speed_rps').value
        )
        self.max_linear_accel = float(
            self.get_parameter('max_linear_accel_mps2').value
        )
        self.max_angular_accel = float(
            self.get_parameter('max_angular_accel_rps2').value
        )

        input_topic = str(self.get_parameter('input_cmd_topic').value)
        output_topic = str(self.get_parameter('output_cmd_topic').value)
        scan_topic = str(self.get_parameter('scan_topic').value)
        ultrasonic_topic = str(self.get_parameter('ultrasonic_topic').value)
        emergency_topic = str(self.get_parameter('emergency_stop_topic').value)
        status_topic = str(self.get_parameter('status_topic').value)

        self.last_cmd: Optional[Twist] = None
        self.last_cmd_stamp: Optional[float] = None
        self.last_scan_stamp: Optional[float] = None
        self.last_ultrasonic_stamp: Optional[float] = None
        self.front_blocked = False
        self.rear_blocked = False
        self.rotation_blocked = False
        self.ultrasonic_front_blocked = False
        self.ultrasonic_rear_blocked = False
        self.emergency_stop = False
        self.previous_linear = 0.0
        self.previous_angular = 0.0
        self.previous_time: Optional[float] = None
        self.last_status = ''

        self.create_subscription(Twist, input_topic, self.cmd_cb, 10)
        self.create_subscription(
            LaserScan,
            scan_topic,
            self.scan_cb,
            qos_profile_sensor_data,
        )
        if self.use_ultrasonic:
            self.create_subscription(
                Int32MultiArray,
                ultrasonic_topic,
                self.ultrasonic_cb,
                10,
            )
        self.create_subscription(Bool, emergency_topic, self.emergency_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, output_topic, 10)
        self.status_pub = self.create_publisher(String, status_topic, 10)

        period = 1.0 / max(self.control_hz, 1.0)
        self.create_timer(period, self.filter_step)

    def cmd_cb(self, msg: Twist) -> None:
        self.last_cmd = msg
        self.last_cmd_stamp = self.now_sec()

    def emergency_cb(self, msg: Bool) -> None:
        self.emergency_stop = bool(msg.data)

    def scan_cb(self, msg: LaserScan) -> None:
        front_count = 0
        rear_count = 0
        rotation_count = 0
        for index, distance in enumerate(msg.ranges):
            if not math.isfinite(distance):
                continue
            if distance < msg.range_min or distance > msg.range_max:
                continue
            angle = msg.angle_min + index * msg.angle_increment + self.scan_yaw_offset
            x = distance * math.cos(angle)
            y = distance * math.sin(angle)
            if distance <= self.rotation_stop_radius:
                rotation_count += 1
            if abs(y) > self.corridor_half_width:
                continue
            if 0.0 < x <= self.front_stop_distance:
                front_count += 1
            elif -self.rear_stop_distance <= x < 0.0:
                rear_count += 1
        self.front_blocked = front_count >= self.min_obstacle_points
        self.rear_blocked = rear_count >= self.min_obstacle_points
        self.rotation_blocked = rotation_count >= self.min_obstacle_points
        self.last_scan_stamp = self.now_sec()

    @staticmethod
    def ultrasonic_blocked(values, indices, threshold_cm: int) -> bool:
        return any(
            0 < int(values[index]) <= threshold_cm
            for index in indices
            if 0 <= index < len(values)
        )

    def ultrasonic_cb(self, msg: Int32MultiArray) -> None:
        self.ultrasonic_front_blocked = self.ultrasonic_blocked(
            msg.data,
            self.ultrasonic_front_indices,
            self.ultrasonic_front_stop,
        )
        self.ultrasonic_rear_blocked = self.ultrasonic_blocked(
            msg.data,
            self.ultrasonic_rear_indices,
            self.ultrasonic_rear_stop,
        )
        self.last_ultrasonic_stamp = self.now_sec()

    def publish_status(self, state: str) -> None:
        if state == self.last_status:
            return
        self.last_status = state
        self.status_pub.publish(
            json_message(
                {
                    'state': state,
                    'front_blocked': self.front_blocked,
                    'rear_blocked': self.rear_blocked,
                    'rotation_blocked': self.rotation_blocked,
                    'ultrasonic_front_blocked': self.ultrasonic_front_blocked,
                    'ultrasonic_rear_blocked': self.ultrasonic_rear_blocked,
                    'emergency_stop': self.emergency_stop,
                }
            )
        )

    def publish_stop(self, reason: str) -> None:
        self.cmd_pub.publish(Twist())
        self.previous_linear = 0.0
        self.previous_angular = 0.0
        self.previous_time = self.now_sec()
        self.publish_status(reason)

    def filter_step(self) -> None:
        now = self.now_sec()
        if self.emergency_stop:
            self.publish_stop('EMERGENCY_STOP')
            return
        if self.last_cmd is None or self.last_cmd_stamp is None:
            self.publish_stop('NO_COMMAND')
            return
        if now - self.last_cmd_stamp > self.command_timeout:
            self.publish_stop('COMMAND_TIMEOUT')
            return
        scan_fresh = (
            self.last_scan_stamp is not None
            and now - self.last_scan_stamp <= self.scan_timeout
        )
        if self.require_scan and not scan_fresh:
            self.publish_stop('SCAN_TIMEOUT')
            return
        ultrasonic_fresh = (
            self.last_ultrasonic_stamp is not None
            and now - self.last_ultrasonic_stamp <= self.ultrasonic_timeout
        )
        if self.use_ultrasonic and self.require_ultrasonic and not ultrasonic_fresh:
            self.publish_stop('ULTRASONIC_TIMEOUT')
            return

        target_linear = clamp(
            float(self.last_cmd.linear.x),
            -self.max_linear_speed,
            self.max_linear_speed,
        )
        target_angular = clamp(
            float(self.last_cmd.angular.z),
            -self.max_angular_speed,
            self.max_angular_speed,
        )
        ultrasonic_front_blocked = (
            self.use_ultrasonic
            and ultrasonic_fresh
            and self.ultrasonic_front_blocked
        )
        ultrasonic_rear_blocked = (
            self.use_ultrasonic
            and ultrasonic_fresh
            and self.ultrasonic_rear_blocked
        )
        if target_linear > 0.0 and (
            self.front_blocked or ultrasonic_front_blocked
        ):
            self.publish_stop('FRONT_OBSTACLE')
            return
        if target_linear < 0.0 and (
            self.rear_blocked or ultrasonic_rear_blocked
        ):
            self.publish_stop('REAR_OBSTACLE')
            return
        if (
            abs(target_linear) < 0.005
            and abs(target_angular) > 0.01
            and self.rotation_blocked
        ):
            self.publish_stop('ROTATION_OBSTACLE')
            return

        if self.previous_time is not None:
            dt = max(0.0, min(now - self.previous_time, 0.25))
            target_linear = self.previous_linear + clamp(
                target_linear - self.previous_linear,
                -self.max_linear_accel * dt,
                self.max_linear_accel * dt,
            )
            target_angular = self.previous_angular + clamp(
                target_angular - self.previous_angular,
                -self.max_angular_accel * dt,
                self.max_angular_accel * dt,
            )

        output = Twist()
        output.linear.x = target_linear
        output.angular.z = target_angular
        self.cmd_pub.publish(output)
        self.previous_linear = target_linear
        self.previous_angular = target_angular
        self.previous_time = now
        self.publish_status('CLEAR')

    def stop(self) -> None:
        self.cmd_pub.publish(Twist())


def main(args=None) -> None:
    run_node(SafetyNode, args)


if __name__ == '__main__':
    main()
