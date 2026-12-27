"""quaill_watch: listens to joystick and command topics and says when a stick is making the commands while the robot is
reported (or, without reports, assumed) to drive itself.

It only listens. The one thing it publishes is a line of JSON on /quaill/alert (and a log warning). It never sends a
command, never stops a robot and is not a safety function. Needs the checker in the same Python (`pip install .` in the
repository root).

    ros2 run quaill_recorder watch
    ros2 run quaill_recorder watch --ros-args -p known:='["/joy=/teleop/cmd_vel"]'     # which topic which stick feeds
    ros2 run quaill_recorder watch --ros-args -p usual:=/nav/cmd_vel     # the planner's topic: says when anything else steers

Not yet run on a physical robot.
"""
from __future__ import annotations

import json

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import String

from quaill.live import LiveWatch

ALERT_TOPIC = "/quaill/alert"
CONTROL_TOPIC = "/quaill/control_mode"
WATCHED = {"sensor_msgs/msg/Joy", "geometry_msgs/msg/Twist", "geometry_msgs/msg/TwistStamped", "ackermann_msgs/msg/AckermannDrive", "ackermann_msgs/msg/AckermannDriveStamped"}


class WatchNode(Node):
    def __init__(self) -> None:
        super().__init__("quaill_watch")
        self.declare_parameter("known", [""])
        self.declare_parameter("usual", "")  # the planner's own command topic, e.g. /nav/cmd_vel
        self.declare_parameter("assume_autonomous", True)
        self.declare_parameter("every_s", 2.0)
        known = dict(x.split("=", 1) for x in self.get_parameter("known").value if "=" in x)
        self.watch = LiveWatch(assume_autonomous=bool(self.get_parameter("assume_autonomous").value), known=known, usual=str(self.get_parameter("usual").value) or None)
        self.links = dict(self.watch.known)
        self.topics: dict[str, object] = {}
        self.pub = self.create_publisher(String, ALERT_TOPIC, 10)
        self.create_timer(2.0, self._subscribe)
        self.create_timer(float(self.get_parameter("every_s").value), self._look)
        self._subscribe()

    def _subscribe(self) -> None:
        # best effort and volatile: such a subscriber can listen to any publisher and never slows one down
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=200, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
        for topic, types in self.get_topic_names_and_types():
            if topic in self.topics or not types or not (types[0] in WATCHED or topic == CONTROL_TOPIC):
                continue
            try:
                kind = get_message(types[0])
            except Exception as e:  # message package not installed here
                self.get_logger().warning(f"cannot listen to {topic} ({types[0]}): {e}")
                self.topics[topic] = None
                continue
            self.topics[topic] = self.create_subscription(kind, topic, lambda m, t=topic, n=types[0]: self._on(t, n, m), qos)
            self.get_logger().info(f"listening to {topic} ({types[0]})")

    def _on(self, topic: str, kind: str, msg) -> None:
        self.watch.add(self.get_clock().now().nanoseconds, topic, "json", kind, json.dumps(message_to_ordereddict(msg)).encode())

    def _look(self) -> None:
        now = self.get_clock().now().nanoseconds
        for a in self.watch.look(now):
            text = f"look at this: {a.commands} is being made by the joystick on {a.stick} while no human is reported in control ({a.why})" if a.kind == "stick" else f"unclear: {a.commands} looks as if the joystick on {a.stick} made it. {a.why}" if a.kind == "unclear" else f"look at this: {a.why}"
            self.get_logger().warning(text)
            self.pub.publish(String(data=json.dumps({"kind": a.kind, "stick": a.stick, "commands": a.commands, "from_ns": a.start, "to_ns": a.end, "why": a.why})))
        if self.watch.known != self.links:
            self.links = dict(self.watch.known)
            self.get_logger().info("joystick feeds: " + ", ".join(f"{k}={v}" for k, v in self.links.items()) + " (give this as the `known` parameter to have it from the start)")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WatchNode()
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
