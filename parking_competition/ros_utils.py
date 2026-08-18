"""Small ROS helpers shared by the parking nodes."""

import json
from typing import Mapping
from typing import Type

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from std_msgs.msg import String


class ParkingNode(Node):
    """Node base with the clock and shutdown hooks used by this package."""

    def now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def stop(self) -> None:
        pass


def latched_qos() -> QoSProfile:
    profile = QoSProfile(depth=1)
    profile.reliability = ReliabilityPolicy.RELIABLE
    profile.durability = DurabilityPolicy.TRANSIENT_LOCAL
    return profile


def text_message(data: str) -> String:
    msg = String()
    msg.data = data
    return msg


def json_message(data: Mapping) -> String:
    return text_message(json.dumps(data, separators=(',', ':')))


def run_node(node_type: Type[ParkingNode], args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = node_type()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if node is not None:
                node.stop()
        finally:
            if node is not None:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
