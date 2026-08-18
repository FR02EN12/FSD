"""Build odometry from the Xycar IMU yaw and VESC wheel speed."""

import math
from typing import Optional

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32MultiArray
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

from parking_competition.geometry import normalize_angle
from parking_competition.geometry import quaternion_from_yaw
from parking_competition.ros_utils import json_message
from parking_competition.ros_utils import ParkingNode
from parking_competition.ros_utils import run_node
from parking_competition.xycar_interface import quaternion_yaw


class XycarOdometryNode(ParkingNode):
    def __init__(self) -> None:
        super().__init__('xycar_odometry')
        self.declare_parameter('publish_rate_hz', 30.0)
        self.declare_parameter('imu_topic', '/imu')
        self.declare_parameter('vesc_topic', '/vesc/state')
        self.declare_parameter('motor_topic', '/xycar_motor')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('status_topic', '/parking/odometry_status')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('imu_timeout_sec', 0.3)
        self.declare_parameter('vesc_timeout_sec', 0.3)
        self.declare_parameter('motor_timeout_sec', 0.3)
        self.declare_parameter('erpm_per_ms', 4614.0)
        self.declare_parameter('cmd_to_ms', 0.08)
        self.declare_parameter('legacy_quaternion_order', True)
        self.declare_parameter('zero_yaw_on_first_imu', True)
        self.declare_parameter('use_motor_speed_fallback', False)

        self.publish_rate = float(self.get_parameter('publish_rate_hz').value)
        self.imu_timeout = float(self.get_parameter('imu_timeout_sec').value)
        self.vesc_timeout = float(
            self.get_parameter('vesc_timeout_sec').value
        )
        self.motor_timeout = float(
            self.get_parameter('motor_timeout_sec').value
        )
        self.erpm_per_ms = float(self.get_parameter('erpm_per_ms').value)
        self.cmd_to_ms = float(self.get_parameter('cmd_to_ms').value)
        self.legacy_order = bool(
            self.get_parameter('legacy_quaternion_order').value
        )
        self.zero_first_yaw = bool(
            self.get_parameter('zero_yaw_on_first_imu').value
        )
        self.use_motor_fallback = bool(
            self.get_parameter('use_motor_speed_fallback').value
        )
        if self.erpm_per_ms <= 0.0 or self.cmd_to_ms <= 0.0:
            raise ValueError('odometry speed conversion constants must be positive')

        self.odom_frame = str(self.get_parameter('odom_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        imu_topic = str(self.get_parameter('imu_topic').value)
        vesc_topic = str(self.get_parameter('vesc_topic').value)
        motor_topic = str(self.get_parameter('motor_topic').value)
        odom_topic = str(self.get_parameter('odom_topic').value)
        status_topic = str(self.get_parameter('status_topic').value)

        self.create_subscription(
            Imu,
            imu_topic,
            self.imu_cb,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Float32MultiArray,
            vesc_topic,
            self.vesc_cb,
            10,
        )
        if self.use_motor_fallback:
            self.create_subscription(
                Float32MultiArray,
                motor_topic,
                self.motor_cb,
                10,
            )
        self.odom_pub = self.create_publisher(Odometry, odom_topic, 10)
        self.status_pub = self.create_publisher(String, status_topic, 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.yaw_reference: Optional[float] = None
        self.yaw_rate = 0.0
        self.imu_stamp: Optional[float] = None
        self.vesc_speed = 0.0
        self.vesc_stamp: Optional[float] = None
        self.motor_speed = 0.0
        self.motor_stamp: Optional[float] = None
        self.last_update: Optional[float] = None
        self.last_state = ''

        period = 1.0 / max(self.publish_rate, 1.0)
        self.create_timer(period, self.publish_step)

    def imu_cb(self, msg: Imu) -> None:
        raw_yaw = quaternion_yaw(
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w,
            self.legacy_order,
        )
        if self.yaw_reference is None:
            self.yaw_reference = raw_yaw if self.zero_first_yaw else 0.0
            self.get_logger().info('Captured initial IMU yaw reference')
        self.yaw = normalize_angle(raw_yaw - self.yaw_reference)
        self.yaw_rate = float(msg.angular_velocity.z)
        self.imu_stamp = self.now_sec()

    def vesc_cb(self, msg: Float32MultiArray) -> None:
        if len(msg.data) < 3:
            self.get_logger().warn(
                '/vesc/state requires [voltage, current, eRPM, ...]',
                throttle_duration_sec=2.0,
            )
            return
        erpm = float(msg.data[2])
        if not math.isfinite(erpm):
            return
        self.vesc_speed = erpm / self.erpm_per_ms
        self.vesc_stamp = self.now_sec()

    def motor_cb(self, msg: Float32MultiArray) -> None:
        if len(msg.data) < 2:
            return
        command = float(msg.data[1])
        if not math.isfinite(command):
            return
        self.motor_speed = command * self.cmd_to_ms
        self.motor_stamp = self.now_sec()

    def publish_status(self, state: str, speed_source: str) -> None:
        status_key = f'{state}:{speed_source}'
        if status_key == self.last_state:
            return
        self.last_state = status_key
        self.status_pub.publish(
            json_message(
                {'state': state, 'speed_source': speed_source}
            )
        )

    def publish_step(self) -> None:
        now = self.now_sec()
        dt = 0.0
        if self.last_update is not None:
            dt = max(0.0, min(now - self.last_update, 0.2))
        self.last_update = now

        imu_fresh = (
            self.imu_stamp is not None
            and now - self.imu_stamp <= self.imu_timeout
        )
        vesc_fresh = (
            self.vesc_stamp is not None
            and now - self.vesc_stamp <= self.vesc_timeout
        )
        motor_fresh = (
            self.motor_stamp is not None
            and now - self.motor_stamp <= self.motor_timeout
        )

        if vesc_fresh:
            speed = self.vesc_speed
            speed_source = 'vesc'
        elif self.use_motor_fallback and motor_fresh:
            speed = self.motor_speed
            speed_source = 'motor_command_fallback'
        else:
            speed = 0.0
            speed_source = 'none'

        if imu_fresh:
            self.x += speed * math.cos(self.yaw) * dt
            self.y += speed * math.sin(self.yaw) * dt
            state = 'ACTIVE' if speed_source != 'none' else 'VESC_TIMEOUT'
        else:
            speed = 0.0
            state = 'IMU_TIMEOUT'

        qx, qy, qz, qw = quaternion_from_yaw(self.yaw)
        stamp = self.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = speed
        odom.twist.twist.angular.z = self.yaw_rate if imu_fresh else 0.0
        odom.pose.covariance[0] = 0.05
        odom.pose.covariance[7] = 0.05
        odom.pose.covariance[35] = 0.03
        odom.twist.covariance[0] = 0.08
        odom.twist.covariance[7] = 0.08
        odom.twist.covariance[35] = 0.05
        self.odom_pub.publish(odom)

        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = self.odom_frame
        transform.child_frame_id = self.base_frame
        transform.transform.translation.x = self.x
        transform.transform.translation.y = self.y
        transform.transform.rotation.x = qx
        transform.transform.rotation.y = qy
        transform.transform.rotation.z = qz
        transform.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(transform)
        self.publish_status(state, speed_source)


def main(args=None) -> None:
    run_node(XycarOdometryNode, args)


if __name__ == '__main__':
    main()
