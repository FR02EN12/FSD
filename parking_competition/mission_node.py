from typing import Optional

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from std_msgs.msg import String
from std_srvs.srv import Trigger

from parking_competition.geometry import cubic_parking_path
from parking_competition.geometry import Pose2D
from parking_competition.geometry import quaternion_from_yaw
from parking_competition.mission_plan import build_mission_steps
from parking_competition.mission_plan import MissionStep
from parking_competition.ros_utils import json_message
from parking_competition.ros_utils import latched_qos
from parking_competition.ros_utils import ParkingNode
from parking_competition.ros_utils import run_node
from parking_competition.ros_utils import text_message


class MissionNode(ParkingNode):
    def __init__(self) -> None:
        super().__init__('parking_mission')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('navigate_action', '/navigate_to_pose')
        self.declare_parameter('source_topic', '/parking/control_source')
        self.declare_parameter('path_topic', '/parking/precision_path')
        self.declare_parameter('maneuver_command_topic', '/parking/maneuver_command')
        self.declare_parameter('maneuver_complete_topic', '/parking/maneuver_complete')
        self.declare_parameter('mission_status_topic', '/parking/mission_status')
        self.declare_parameter('auto_start', False)
        self.declare_parameter('auto_start_delay_sec', 3.0)
        self.declare_parameter('start_pose', [1.8, 0.9, 3.14])
        self.declare_parameter('zone_a_pose', [0.0, 4.2, 0.0])
        self.declare_parameter('zone_a_entry_pose', [0.9, 4.2, 0.0])
        self.declare_parameter('zone_b_pose', [2.1, 3.3, -1.57])
        self.declare_parameter('zone_b_entry_pose', [2.75, 2.55, -1.57])
        self.declare_parameter('a_control_distance_m', 0.35)
        self.declare_parameter('b_control_distance_m', 0.45)
        self.declare_parameter('path_samples', 61)
        self.declare_parameter('parking_hold_sec', 2.0)
        self.declare_parameter('nav_timeout_sec', 120.0)
        self.declare_parameter('parking_timeout_sec', 60.0)
        self.declare_parameter('step_delay_sec', 0.5)

        self.map_frame = str(self.get_parameter('map_frame').value)
        self.navigate_action = str(self.get_parameter('navigate_action').value)
        self.auto_start = bool(self.get_parameter('auto_start').value)
        self.auto_start_delay = float(
            self.get_parameter('auto_start_delay_sec').value
        )
        self.path_samples = int(self.get_parameter('path_samples').value)
        self.step_delay = float(self.get_parameter('step_delay_sec').value)
        nav_timeout = float(self.get_parameter('nav_timeout_sec').value)
        parking_timeout = float(self.get_parameter('parking_timeout_sec').value)
        parking_hold = float(self.get_parameter('parking_hold_sec').value)
        a_control = float(self.get_parameter('a_control_distance_m').value)
        b_control = float(self.get_parameter('b_control_distance_m').value)

        start = self.read_pose('start_pose')
        zone_a = self.read_pose('zone_a_pose')
        a_entry = self.read_pose('zone_a_entry_pose')
        zone_b = self.read_pose('zone_b_pose')
        b_entry = self.read_pose('zone_b_entry_pose')
        self.steps = build_mission_steps(
            start,
            zone_a,
            a_entry,
            zone_b,
            b_entry,
            nav_timeout,
            parking_timeout,
            parking_hold,
            a_control,
            b_control,
        )

        status_qos = latched_qos()
        source_topic = str(self.get_parameter('source_topic').value)
        path_topic = str(self.get_parameter('path_topic').value)
        command_topic = str(self.get_parameter('maneuver_command_topic').value)
        complete_topic = str(self.get_parameter('maneuver_complete_topic').value)
        status_topic = str(self.get_parameter('mission_status_topic').value)
        self.source_pub = self.create_publisher(String, source_topic, status_qos)
        self.path_pub = self.create_publisher(Path, path_topic, status_qos)
        self.command_pub = self.create_publisher(String, command_topic, status_qos)
        self.status_pub = self.create_publisher(String, status_topic, status_qos)
        self.create_subscription(String, complete_topic, self.complete_cb, 10)
        self.create_service(Trigger, '/parking/start_mission', self.start_cb)
        self.create_service(Trigger, '/parking/cancel_mission', self.cancel_cb)
        self.nav_client = ActionClient(self, NavigateToPose, self.navigate_action)

        self.state = 'IDLE'
        self.step_index = 0
        self.step_started_at: Optional[float] = None
        self.next_step_at = 0.0
        self.nav_goal_sent = False
        self.nav_goal_handle = None
        self.token = 0
        self.startup_time = self.now_sec()
        self.auto_start_consumed = False
        self.last_server_warning = 0.0
        self.set_source('STOP')
        self.publish_status('Ready; call /parking/start_mission')
        self.create_timer(0.1, self.mission_tick)

    def read_pose(self, parameter_name: str) -> Pose2D:
        values = list(self.get_parameter(parameter_name).value)
        if len(values) != 3:
            raise ValueError(f'{parameter_name} must contain [x, y, yaw]')
        return Pose2D(*(float(value) for value in values))

    def current_step(self) -> Optional[MissionStep]:
        if 0 <= self.step_index < len(self.steps):
            return self.steps[self.step_index]
        return None

    def set_source(self, source: str) -> None:
        self.source_pub.publish(text_message(source))

    def publish_status(self, message: str = '') -> None:
        step = self.current_step()
        self.status_pub.publish(
            json_message(
                {
                    'state': self.state,
                    'step_index': self.step_index,
                    'step_count': len(self.steps),
                    'step': step.name if step else '',
                    'message': message,
                }
            )
        )

    def start_cb(self, request, response):
        del request
        if self.state == 'RUNNING':
            response.success = False
            response.message = 'Mission is already running'
            return response
        self.start_mission()
        response.success = True
        response.message = 'Parking mission started'
        return response

    def cancel_cb(self, request, response):
        del request
        if self.nav_goal_handle is not None:
            self.nav_goal_handle.cancel_goal_async()
        self.token += 1
        self.state = 'CANCELED'
        self.step_started_at = None
        self.set_source('STOP')
        self.publish_status('Canceled by operator')
        response.success = True
        response.message = 'Parking mission canceled'
        return response

    def start_mission(self) -> None:
        self.token += 1
        self.state = 'RUNNING'
        self.step_index = 0
        self.step_started_at = None
        self.next_step_at = self.now_sec()
        self.nav_goal_sent = False
        self.nav_goal_handle = None
        self.set_source('STOP')
        self.publish_status('Mission started')

    def mission_tick(self) -> None:
        now = self.now_sec()
        if (
            self.state == 'IDLE'
            and self.auto_start
            and not self.auto_start_consumed
            and now - self.startup_time >= self.auto_start_delay
        ):
            self.auto_start_consumed = True
            self.start_mission()

        if self.state != 'RUNNING' or now < self.next_step_at:
            return
        step = self.current_step()
        if step is None:
            self.state = 'COMPLETE'
            self.set_source('STOP')
            self.publish_status('Start-A-B-start mission complete')
            self.get_logger().info('Parking competition mission complete')
            return

        if self.step_started_at is None:
            self.begin_step(step)
            return
        if now - self.step_started_at > step.timeout_sec:
            self.fail(f'{step.name} timed out after {step.timeout_sec:.1f}s')
            return
        if step.kind == 'NAV' and not self.nav_goal_sent:
            self.try_send_nav_goal(step)
        elif step.kind == 'HOLD' and now - self.step_started_at >= step.hold_sec:
            self.finish_step(step.name)

    def begin_step(self, step: MissionStep) -> None:
        self.step_started_at = self.now_sec()
        self.nav_goal_sent = False
        self.nav_goal_handle = None
        self.token += 1
        self.publish_status('Step started')
        self.get_logger().info(f'Starting {step.name}')
        if step.kind == 'NAV':
            self.set_source('NAV')
            self.try_send_nav_goal(step)
        elif step.kind == 'PARK':
            self.start_parking_step(step)
        elif step.kind == 'HOLD':
            self.set_source('STOP')
        else:
            self.fail(f'Unsupported step kind: {step.kind}')

    def try_send_nav_goal(self, step: MissionStep) -> None:
        if step.target is None:
            self.fail(f'{step.name} has no target')
            return
        if not self.nav_client.server_is_ready():
            now = self.now_sec()
            if now - self.last_server_warning > 2.0:
                self.get_logger().warn(
                    'Waiting for Nav2 navigate_to_pose action server'
                )
                self.last_server_warning = now
            return

        goal = NavigateToPose.Goal()
        goal.pose = self.pose_stamped(step.target)
        self.nav_goal_sent = True
        token = self.token
        future = self.nav_client.send_goal_async(goal)
        future.add_done_callback(
            lambda result, expected=token: self.nav_goal_response(result, expected)
        )

    def nav_goal_response(self, future, token: int) -> None:
        if token != self.token or self.state != 'RUNNING':
            return
        try:
            goal_handle = future.result()
        except Exception as error:
            self.fail(f'Nav2 goal request failed: {error}')
            return
        if not goal_handle.accepted:
            self.fail('Nav2 rejected the goal')
            return
        self.nav_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda result, expected=token: self.nav_result(result, expected)
        )

    def nav_result(self, future, token: int) -> None:
        if token != self.token or self.state != 'RUNNING':
            return
        try:
            status = future.result().status
        except Exception as error:
            self.fail(f'Nav2 result failed: {error}')
            return
        step = self.current_step()
        if status == GoalStatus.STATUS_SUCCEEDED and step is not None:
            self.finish_step(step.name)
        else:
            self.fail(f'Nav2 ended with action status {status}')

    def start_parking_step(self, step: MissionStep) -> None:
        if step.start is None or step.target is None:
            self.fail(f'{step.name} has incomplete path poses')
            return
        path_points = cubic_parking_path(
            step.start,
            step.target,
            step.reverse,
            step.control_distance,
            self.path_samples,
        )
        path = Path()
        path.header.frame_id = self.map_frame
        path.header.stamp = self.get_clock().now().to_msg()
        path.poses = [
            self.pose_stamped(point, path.header.stamp)
            for point in path_points
        ]
        command = json_message(
            {
                'id': step.name,
                'reverse': step.reverse,
                'goal': [step.target.x, step.target.y, step.target.yaw],
            }
        )
        self.set_source('STOP')
        self.path_pub.publish(path)
        self.command_pub.publish(command)
        self.set_source('PARK')

    def pose_stamped(self, pose: Pose2D, stamp=None) -> PoseStamped:
        msg = PoseStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = (
            stamp if stamp is not None else self.get_clock().now().to_msg()
        )
        msg.pose.position.x = pose.x
        msg.pose.position.y = pose.y
        qx, qy, qz, qw = quaternion_from_yaw(pose.yaw)
        msg.pose.orientation.x = qx
        msg.pose.orientation.y = qy
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw
        return msg

    def complete_cb(self, msg: String) -> None:
        if self.state != 'RUNNING':
            return
        step = self.current_step()
        if step is not None and step.kind == 'PARK' and msg.data == step.name:
            self.finish_step(step.name)

    def finish_step(self, expected_name: str) -> None:
        step = self.current_step()
        if step is None or step.name != expected_name:
            return
        self.get_logger().info(f'Completed {step.name}')
        self.token += 1
        self.step_index += 1
        self.step_started_at = None
        self.nav_goal_sent = False
        self.nav_goal_handle = None
        self.next_step_at = self.now_sec() + self.step_delay
        self.set_source('STOP')
        self.publish_status(f'Completed {step.name}')

    def fail(self, reason: str) -> None:
        self.token += 1
        self.state = 'FAILED'
        self.step_started_at = None
        self.set_source('STOP')
        self.publish_status(reason)
        self.get_logger().error(reason)

    def stop(self) -> None:
        self.set_source('STOP')


def main(args=None) -> None:
    run_node(MissionNode, args)


if __name__ == '__main__':
    main()
