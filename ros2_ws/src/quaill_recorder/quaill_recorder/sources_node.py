"""quaill_sources: writes down which programs are connected to the robot's command topics.

It asks ROS every half second and publishes the list on /quaill/sources (std_msgs/String, JSON) when it changes and every
few seconds. It only looks: it never subscribes to a command and never sends one. A program that connects and leaves within
half a second can be missed, a program chooses its own name, and commands that don't go through ROS are not seen."""
from __future__ import annotations

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .sources import Sources, is_command, program

SOURCES_TOPIC = "/quaill/sources"


class SourcesNode(Node):
    def __init__(self) -> None:
        super().__init__("quaill_sources")
        self.declare_parameter("look_every_s", 0.5)
        self.declare_parameter("say_every_s", 5.0)
        plain = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)  # not latched: it is said again every few seconds
        self.pub = self.create_publisher(String, SOURCES_TOPIC, plain)
        self.sources = Sources(float(self.get_parameter("say_every_s").value))
        self.create_timer(float(self.get_parameter("look_every_s").value), self.look)

    def look(self) -> None:
        topics = {}
        for topic, types in self.get_topic_names_and_types():
            if types and is_command(types[0]) and not topic.startswith("/quaill/"):
                topics[topic] = (types[0], [program(i.node_name, i.node_namespace, i.endpoint_gid) for i in self.get_publishers_info_by_topic(topic)])
        line = self.sources.line(self.get_clock().now().nanoseconds, topics)
        if line is not None:
            self.pub.publish(String(data=line))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SourcesNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
