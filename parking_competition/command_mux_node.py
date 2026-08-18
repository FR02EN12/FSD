from typing import Optional

from geometry_msgs.msg import Twist
from std_msgs.msg import String

from parking_competition.ros_utils import latched_qos
from parking_competition.ros_utils import ParkingNode
from parking_competition.ros_utils import run_node


class CommandMuxNode(ParkingNode):
    def __init__(self) -> None:
        super().__init__('parking_command_mux')
        self.declare_parameter('control_hz', 20.0)
        self.declare_parameter('source_timeout_sec', 0.5)
        self.declare_parameter('nav_cmd_topic', '/cmd_vel_nav')
        self.declare_parameter('parking_cmd_topic', '/cmd_vel_parking')
        self.declare_parameter('output_cmd_topic', '/cmd_vel_selected')
        self.declare_parameter('source_topic', '/parking/control_source')

        self.control_hz = float(self.get_parameter('control_hz').value)
        self.source_timeout = float(self.get_parameter('source_timeout_sec').value)
        nav_topic = str(self.get_parameter('nav_cmd_topic').value)
        parking_topic = str(self.get_parameter('parking_cmd_topic').value)
        output_topic = str(self.get_parameter('output_cmd_topic').value)
        source_topic = str(self.get_parameter('source_topic').value)

        self.source = 'STOP'
        self.nav_cmd: Optional[Twist] = None
        self.nav_stamp: Optional[float] = None
        self.parking_cmd: Optional[Twist] = None
        self.parking_stamp: Optional[float] = None

        self.create_subscription(
            String,
            source_topic,
            self.source_cb,
            latched_qos(),
        )
        self.create_subscription(Twist, nav_topic, self.nav_cb, 10)
        self.create_subscription(Twist, parking_topic, self.parking_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, output_topic, 10)

        period = 1.0 / max(self.control_hz, 1.0)
        self.create_timer(period, self.publish_selected)

    def source_cb(self, msg: String) -> None:
        source = msg.data.strip().upper()
        self.source = source if source in ('NAV', 'PARK') else 'STOP'

    def nav_cb(self, msg: Twist) -> None:
        self.nav_cmd = msg
        self.nav_stamp = self.now_sec()

    def parking_cb(self, msg: Twist) -> None:
        self.parking_cmd = msg
        self.parking_stamp = self.now_sec()

    def fresh(self, stamp: Optional[float]) -> bool:
        return stamp is not None and (self.now_sec() - stamp) <= self.source_timeout

    def publish_selected(self) -> None:
        if (
            self.source == 'NAV'
            and self.nav_cmd is not None
            and self.fresh(self.nav_stamp)
        ):
            self.cmd_pub.publish(self.nav_cmd)
            return
        if (
            self.source == 'PARK'
            and self.parking_cmd is not None
            and self.fresh(self.parking_stamp)
        ):
            self.cmd_pub.publish(self.parking_cmd)
            return
        self.cmd_pub.publish(Twist())

    def stop(self) -> None:
        self.cmd_pub.publish(Twist())


def main(args=None) -> None:
    run_node(CommandMuxNode, args)


if __name__ == '__main__':
    main()
