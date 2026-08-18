import json
import math
from typing import Dict
from typing import Optional

from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer
from tf2_ros import TransformException
from tf2_ros import TransformListener

from parking_competition.geometry import clamp
from parking_competition.geometry import normalize_angle
from parking_competition.ros_utils import json_message
from parking_competition.ros_utils import latched_qos
from parking_competition.ros_utils import ParkingNode
from parking_competition.ros_utils import run_node
from parking_competition.ros_utils import text_message


def yaw_from_quaternion(quaternion) -> float:
    siny_cosp = 2.0 * (
        quaternion.w * quaternion.z + quaternion.x * quaternion.y
    )
    cosy_cosp = 1.0 - 2.0 * (
        quaternion.y * quaternion.y + quaternion.z * quaternion.z
    )
    return math.atan2(siny_cosp, cosy_cosp)


class PathControllerNode(ParkingNode):
    def __init__(self) -> None:
        super().__init__('parking_path_controller')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('control_hz', 20.0)
        self.declare_parameter('path_topic', '/parking/precision_path')
        self.declare_parameter('command_topic', '/parking/maneuver_command')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel_parking')
        self.declare_parameter('complete_topic', '/parking/maneuver_complete')
        self.declare_parameter('status_topic', '/parking/controller_status')
        self.declare_parameter('lookahead_distance_m', 0.18)
        self.declare_parameter('reverse_lookahead_distance_m', 0.16)
        self.declare_parameter('forward_speed_mps', 0.07)
        self.declare_parameter('reverse_speed_mps', 0.055)
        self.declare_parameter('minimum_speed_mps', 0.025)
        self.declare_parameter('max_angular_speed_rps', 0.65)
        self.declare_parameter('position_tolerance_m', 0.045)
        self.declare_parameter('yaw_tolerance_rad', 0.10)
        self.declare_parameter('final_yaw_gain', 1.8)
        self.declare_parameter('allow_in_place_final_rotation', True)

        self.map_frame = str(self.get_parameter('map_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.control_hz = float(self.get_parameter('control_hz').value)
        self.lookahead = float(self.get_parameter('lookahead_distance_m').value)
        self.reverse_lookahead = float(
            self.get_parameter('reverse_lookahead_distance_m').value
        )
        self.forward_speed = float(self.get_parameter('forward_speed_mps').value)
        self.reverse_speed = float(self.get_parameter('reverse_speed_mps').value)
        self.minimum_speed = float(self.get_parameter('minimum_speed_mps').value)
        self.max_angular_speed = float(
            self.get_parameter('max_angular_speed_rps').value
        )
        self.position_tolerance = float(
            self.get_parameter('position_tolerance_m').value
        )
        self.yaw_tolerance = float(self.get_parameter('yaw_tolerance_rad').value)
        self.final_yaw_gain = float(self.get_parameter('final_yaw_gain').value)
        self.allow_final_rotation = bool(
            self.get_parameter('allow_in_place_final_rotation').value
        )

        path_topic = str(self.get_parameter('path_topic').value)
        command_topic = str(self.get_parameter('command_topic').value)
        cmd_topic = str(self.get_parameter('cmd_vel_topic').value)
        complete_topic = str(self.get_parameter('complete_topic').value)
        status_topic = str(self.get_parameter('status_topic').value)

        path_qos = latched_qos()
        self.create_subscription(Path, path_topic, self.path_cb, path_qos)
        self.create_subscription(String, command_topic, self.command_cb, path_qos)
        self.cmd_pub = self.create_publisher(Twist, cmd_topic, 10)
        self.complete_pub = self.create_publisher(String, complete_topic, 10)
        self.status_pub = self.create_publisher(String, status_topic, 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.latest_path: Optional[Path] = None
        self.pending_command: Optional[Dict] = None
        self.active_path: Optional[Path] = None
        self.active_id = ''
        self.reverse = False
        self.last_tf_warning = 0.0

        period = 1.0 / max(self.control_hz, 1.0)
        self.create_timer(period, self.control_step)

    def path_cb(self, msg: Path) -> None:
        if len(msg.poses) < 2:
            self.publish_status('PATH_REJECTED', 'path needs at least two poses')
            return
        self.latest_path = msg
        self.try_activate()

    def command_cb(self, msg: String) -> None:
        try:
            command = json.loads(msg.data)
            command['id'] = str(command['id'])
            command['reverse'] = bool(command['reverse'])
            goal = command['goal']
            if len(goal) != 3:
                raise ValueError('goal must contain x, y, yaw')
            command['goal'] = [float(value) for value in goal]
        except (KeyError, TypeError, ValueError, json.JSONDecodeError) as error:
            self.publish_status('COMMAND_REJECTED', str(error))
            return
        self.pending_command = command
        self.try_activate()

    def try_activate(self) -> None:
        if self.latest_path is None or self.pending_command is None:
            return
        goal = self.latest_path.poses[-1].pose
        expected = self.pending_command['goal']
        endpoint_error = math.hypot(
            goal.position.x - expected[0],
            goal.position.y - expected[1],
        )
        if endpoint_error > 0.005:
            return
        self.active_path = self.latest_path
        self.active_id = self.pending_command['id']
        self.reverse = self.pending_command['reverse']
        self.latest_path = None
        self.pending_command = None
        direction = 'REVERSE' if self.reverse else 'FORWARD'
        self.publish_status('ACTIVE', f'{self.active_id}:{direction}')

    def publish_status(self, state: str, detail: str = '') -> None:
        self.status_pub.publish(
            json_message(
                {
                    'state': state,
                    'maneuver': self.active_id,
                    'detail': detail,
                }
            )
        )

    def publish_stop(self) -> None:
        self.cmd_pub.publish(Twist())

    def closest_index(self, x: float, y: float) -> int:
        assert self.active_path is not None
        return min(
            range(len(self.active_path.poses)),
            key=lambda index: (
                (self.active_path.poses[index].pose.position.x - x) ** 2
                + (self.active_path.poses[index].pose.position.y - y) ** 2
            ),
        )

    def lookahead_index(self, closest: int, x: float, y: float) -> int:
        assert self.active_path is not None
        distance = self.reverse_lookahead if self.reverse else self.lookahead
        for index in range(closest, len(self.active_path.poses)):
            point = self.active_path.poses[index].pose.position
            if math.hypot(point.x - x, point.y - y) >= distance:
                return index
        return len(self.active_path.poses) - 1

    def complete(self) -> None:
        maneuver_id = self.active_id
        self.publish_stop()
        self.active_path = None
        self.active_id = ''
        self.complete_pub.publish(text_message(maneuver_id))
        self.publish_status('COMPLETE', maneuver_id)

    def control_step(self) -> None:
        if self.active_path is None:
            self.publish_stop()
            return
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.base_frame,
                Time(),
            )
        except TransformException as error:
            now = self.now_sec()
            if now - self.last_tf_warning > 2.0:
                self.get_logger().warn(f'Waiting for map to base transform: {error}')
                self.last_tf_warning = now
            self.publish_stop()
            return

        x = float(transform.transform.translation.x)
        y = float(transform.transform.translation.y)
        yaw = yaw_from_quaternion(transform.transform.rotation)
        goal = self.active_path.poses[-1].pose
        goal_yaw = yaw_from_quaternion(goal.orientation)
        distance_to_goal = math.hypot(goal.position.x - x, goal.position.y - y)
        yaw_error = normalize_angle(goal_yaw - yaw)

        if distance_to_goal <= self.position_tolerance:
            if abs(yaw_error) <= self.yaw_tolerance:
                self.complete()
                return
            if self.allow_final_rotation:
                cmd = Twist()
                cmd.angular.z = clamp(
                    self.final_yaw_gain * yaw_error,
                    -self.max_angular_speed,
                    self.max_angular_speed,
                )
                self.cmd_pub.publish(cmd)
                return
            self.publish_stop()
            self.publish_status('FINAL_YAW_BLOCKED', f'error={yaw_error:.3f}')
            return

        closest = self.closest_index(x, y)
        target_index = self.lookahead_index(closest, x, y)
        target = self.active_path.poses[target_index].pose.position
        dx = target.x - x
        dy = target.y - y
        local_x = math.cos(yaw) * dx + math.sin(yaw) * dy
        local_y = -math.sin(yaw) * dx + math.cos(yaw) * dy
        actual_lookahead = max(math.hypot(local_x, local_y), 1e-4)

        nominal_speed = self.reverse_speed if self.reverse else self.forward_speed
        speed = min(nominal_speed, max(self.minimum_speed, 0.45 * distance_to_goal))
        if self.reverse:
            alpha = math.atan2(local_y, -local_x)
            curvature = 2.0 * math.sin(alpha) / actual_lookahead
            linear = -speed
        else:
            alpha = math.atan2(local_y, local_x)
            curvature = 2.0 * math.sin(alpha) / actual_lookahead
            linear = speed

        cmd = Twist()
        cmd.linear.x = linear
        cmd.angular.z = clamp(
            linear * curvature,
            -self.max_angular_speed,
            self.max_angular_speed,
        )
        self.cmd_pub.publish(cmd)

    def stop(self) -> None:
        self.publish_stop()


def main(args=None) -> None:
    run_node(PathControllerNode, args)


if __name__ == '__main__':
    main()
