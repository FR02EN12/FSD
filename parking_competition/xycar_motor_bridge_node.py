"""Translate safe Twist commands to the Xycar motor topic."""

from typing import Optional

from geometry_msgs.msg import Twist
from std_msgs.msg import Float32MultiArray
from std_msgs.msg import String

from parking_competition.ros_utils import json_message
from parking_competition.ros_utils import ParkingNode
from parking_competition.ros_utils import run_node
from parking_competition.xycar_interface import DEFAULT_MOTOR_CONFIG
from parking_competition.xycar_interface import XycarCarInterface
from parking_competition.xycar_interface import twist_to_logical_steering


class XycarMotorBridgeNode(ParkingNode):
    def __init__(self) -> None:
        super().__init__('xycar_motor_bridge')
        self.declare_parameter('control_hz', 20.0)
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('motor_topic', '/xycar_motor')
        self.declare_parameter('status_topic', '/parking/xycar_motor_status')
        self.declare_parameter('command_timeout_sec', 0.3)
        self.declare_parameter('wheelbase_m', 0.26)
        self.declare_parameter('max_steering_rad', 0.45)
        self.declare_parameter('steering_sign', -1.0)
        self.declare_parameter('logical_steer_at_max', 100.0)
        self.declare_parameter('minimum_linear_mps', 0.02)
        for name, default in DEFAULT_MOTOR_CONFIG.items():
            self.declare_parameter(name, default)

        self.control_hz = float(self.get_parameter('control_hz').value)
        self.command_timeout = float(
            self.get_parameter('command_timeout_sec').value
        )
        self.wheelbase = float(self.get_parameter('wheelbase_m').value)
        self.max_steering = float(
            self.get_parameter('max_steering_rad').value
        )
        self.steering_sign = float(self.get_parameter('steering_sign').value)
        self.logical_steer_at_max = float(
            self.get_parameter('logical_steer_at_max').value
        )
        self.minimum_linear = float(
            self.get_parameter('minimum_linear_mps').value
        )

        motor_config = {
            name: self.get_parameter(name).value
            for name in DEFAULT_MOTOR_CONFIG
        }
        self.interface = XycarCarInterface(motor_config)

        cmd_topic = str(self.get_parameter('cmd_vel_topic').value)
        motor_topic = str(self.get_parameter('motor_topic').value)
        status_topic = str(self.get_parameter('status_topic').value)
        self.create_subscription(Twist, cmd_topic, self.command_cb, 10)
        self.motor_pub = self.create_publisher(
            Float32MultiArray,
            motor_topic,
            10,
        )
        self.status_pub = self.create_publisher(String, status_topic, 10)

        self.last_command: Optional[Twist] = None
        self.last_command_stamp: Optional[float] = None
        self.last_state = ''
        period = 1.0 / max(self.control_hz, 1.0)
        self.create_timer(period, self.control_step)

    def command_cb(self, msg: Twist) -> None:
        self.last_command = msg
        self.last_command_stamp = self.now_sec()

    def publish_motor(self, angle: float, speed: float) -> None:
        msg = Float32MultiArray()
        msg.data = [float(angle), float(speed)]
        self.motor_pub.publish(msg)

    def publish_status(
        self,
        state: str,
        linear: float = 0.0,
        angular: float = 0.0,
        motor_angle: float = 0.0,
        motor_speed: float = 0.0,
    ) -> None:
        if state == self.last_state and state != 'ACTIVE':
            return
        self.last_state = state
        self.status_pub.publish(
            json_message(
                {
                    'state': state,
                    'linear_mps': round(linear, 4),
                    'angular_rps': round(angular, 4),
                    'motor_angle': round(motor_angle, 3),
                    'motor_speed': round(motor_speed, 3),
                }
            )
        )

    def publish_stop(self, reason: str) -> None:
        self.interface.reset()
        self.publish_motor(self.interface.steer_trim, 0.0)
        self.publish_status(
            reason,
            motor_angle=self.interface.steer_trim,
        )

    def control_step(self) -> None:
        now = self.now_sec()
        if self.last_command is None or self.last_command_stamp is None:
            self.publish_stop('NO_COMMAND')
            return
        if now - self.last_command_stamp > self.command_timeout:
            self.publish_stop('COMMAND_TIMEOUT')
            return

        linear = float(self.last_command.linear.x)
        angular = float(self.last_command.angular.z)
        if abs(linear) < self.minimum_linear and abs(angular) < 1e-6:
            self.publish_stop('STOPPED')
            return

        try:
            logical_angle = twist_to_logical_steering(
                linear,
                angular,
                self.wheelbase,
                self.max_steering,
                self.steering_sign,
                self.logical_steer_at_max,
                self.minimum_linear,
            )
        except ValueError as error:
            self.publish_stop('PURE_ROTATION_REJECTED')
            self.get_logger().warn(str(error), throttle_duration_sec=2.0)
            return

        logical_speed = self.interface.ms_to_cmd(linear)
        motor_angle, motor_speed = self.interface.to_motor(
            logical_angle,
            logical_speed,
        )
        self.publish_motor(motor_angle, motor_speed)
        self.publish_status(
            'ACTIVE',
            linear,
            angular,
            motor_angle,
            motor_speed,
        )

    def stop(self) -> None:
        self.publish_stop('SHUTDOWN')


def main(args=None) -> None:
    run_node(XycarMotorBridgeNode, args)


if __name__ == '__main__':
    main()
