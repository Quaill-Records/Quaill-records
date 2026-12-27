"""What quaill_sources writes down, without ROS in it: which programs could send commands to the robot."""
from __future__ import annotations

import json

COMMANDS = ("Twist", "TwistStamped", "AckermannDrive", "AckermannDriveStamped", "JointTrajectory", "Float64MultiArray", "MultiDOFJointTrajectory", "JointJog", "TwistStampedArray", "Joy")


def is_command(type_name: str) -> bool:
    return type_name.rsplit("/", 1)[-1] in COMMANDS


def program(name: str, namespace: str, gid) -> str:
    """the program's full name; some middleware can't say it, then a stand-in that at least stays the same"""
    if not name or name.startswith("_"):
        return "unnamed " + "".join(f"{b:02x}" for b in bytes(gid))[:32]
    return (namespace.rstrip("/") + "/" + name) if namespace else "/" + name


class Sources:
    def __init__(self, every_s: float = 5.0) -> None:
        self.every_ns, self.last, self.said_at = int(every_s * 1e9), None, None

    def line(self, now_ns: int, topics: dict[str, tuple[str, list[str]]]) -> str | None:
        """The text to publish now, or None. topics: name -> (type, programs that can publish on it). It is said at once when
        something changed and again every few seconds, so that a log shows when nobody was looking."""
        seen = {t: {"type": k, "from": sorted(p)} for t, (k, p) in sorted(topics.items()) if p}
        if seen == self.last and self.said_at is not None and now_ns - self.said_at < self.every_ns:
            return None
        self.last, self.said_at = seen, now_ns
        return json.dumps({"v": 1, "every_s": self.every_ns / 1e9, "topics": seen}, sort_keys=True)
