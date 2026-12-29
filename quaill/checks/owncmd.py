"""Commands in message types that a lab or company made up. Which of a robot's topics steers it, the log doesn't say, and guessing would accuse
somebody one day: so such topics are only named, and are read once somebody points at them (quaill drove LOG --commands TOPIC)."""
from __future__ import annotations

import json
import re

from ..mcapio import UnreadableLog, to_plain
from .trace import COMMAND_TYPES

KNOWN = {"sensor_msgs", "nav_msgs", "tf2_msgs", "tf", "diagnostic_msgs", "rosgraph_msgs", "rcl_interfaces", "visualization_msgs", "quaill_msgs", "trajectory_msgs", "control_msgs", "dynamic_reconfigure", "actionlib_msgs", "bond", "map_msgs"}
SOUNDS = re.compile(r"cmd|command|control|ctrl|drive|steer|throttle|teleop|setpoint", re.I)
NOT = re.compile(r"stat(us|e)|report|feedback|reading|odom|measured|mode|driver|event|diagnos", re.I)
MOST = 6  # numbers of a command


def candidates(log) -> list[str]:
    """topics that sound like commands, of a type that isn't read by itself"""
    kinds: dict[str, str] = {}
    for m in log.messages:
        kinds.setdefault(m.topic, m.schema_name or "")
    out = []
    for topic, kind in kinds.items():
        package, name = kind.split("/", 1)[0], kind.rsplit("/", 1)[-1]
        if package in KNOWN or name in COMMAND_TYPES or topic.startswith("/quaill/") or log.topic_counts[topic] < 20:
            continue
        if SOUNDS.search(topic + " " + name) and not NOT.search(topic + " " + name):
            out.append(topic)
    return sorted(out, key=lambda t: -log.topic_counts[t])[:4]


def hint(log) -> str:
    """a sentence for a report that found no drive commands, or nothing"""
    c = candidates(log) if log else []
    if not c:
        return ""
    return f"Of a kind that it doesn't read by itself, this log has {', '.join(c)}. If one of these steers the robot, run it again with: --commands {c[0].lstrip('/')}"


def _leaves(o, name="") -> list[tuple[str, float]]:
    if isinstance(o, dict):
        return [x for k, v in o.items() if k not in ("header", "stamp", "layout") for x in _leaves(v, f"{name}.{k}" if name else k)]
    if isinstance(o, list):
        return [x for i, v in enumerate(o[:64]) for x in _leaves(v, f"{name}[{i}]")]
    return [(name, float(o))] if isinstance(o, (int, float)) and not isinstance(o, bool) else []


def _ros1(m, stores: dict):
    """a ROS 1 message of any type, read by the definition that the bag carries"""
    from rosbags.typesys import Stores, get_types_from_msg, get_typestore

    kind = m.schema_name if "/msg/" in m.schema_name else m.schema_name.replace("/", "/msg/", 1)
    if kind not in stores:
        stores[kind] = get_typestore(Stores.ROS1_NOETIC)
        types = get_types_from_msg(m.schema_data.decode("utf-8", "replace"), kind)
        stores[kind].register({k: v for k, v in types.items() if k not in stores[kind].fielddefs})
    return _plain(to_plain(stores[kind].deserialize_ros1(m.data, kind)))


def _plain(o):
    if isinstance(o, dict):
        return {k: _plain(v) for k, v in o.items() if not k.startswith("__")}
    if isinstance(o, list):
        return [_plain(x) for x in o]
    return _plain(o.tolist()) if hasattr(o, "tolist") else o


def read_as_commands(log, topics) -> None:
    """From here on these topics are commands like any other: the numbers of theirs that change, at most six. Raises UnreadableLog with the reason."""
    found = []
    for topic in topics:
        if topic not in log.topic_counts and "/" + topic in log.topic_counts:
            topic = "/" + topic  # some shells turn a leading slash into a path, so it may be left out
        found.append(topic)
        rows = [m for m in log.messages if m.topic == topic]
        if not rows:
            c = candidates(log)
            has = sorted(log.topic_counts)
            raise UnreadableLog(f"the log itself can be read, but there is no topic {topic} in this log" + (f"; it has {', '.join(c)}" if c else f"; its topics are {', '.join(has[:12])}{f' and {len(has) - 12} more' if len(has) > 12 else ''}" if has else ""))
        if rows[0].schema_name and rows[0].schema_name.rsplit("/", 1)[-1] in COMMAND_TYPES:
            continue  # read anyway
        if any(isinstance(b := m.body(), dict) and b.get("buttons") for m in rows if (m.schema_name or "").rsplit("/", 1)[-1].lower() == "joy"):
            raise UnreadableLog(f"{topic} holds a joystick's messages, buttons included. They are looked at anyway, and read as commands they would no longer show who held it")
        stores: dict = {}
        read = []
        for m in rows:
            try:
                body = _ros1(m, stores) if m.encoding == "ros1" and m.schema_data else m.body()
            except Exception:
                body = None
            v = dict(_leaves(body)) if isinstance(body, dict) else {}
            if v:
                read.append((m, v))
        if len(read) < len(rows) / 2:
            raise UnreadableLog(f"the messages on {topic} ({rows[0].schema_name}) can't be decoded: the log doesn't carry their definition, or they hold no numbers")
        names = [k for k in read[0][1] if all(k in v for _, v in read)]
        line = {k: [v[k] for _, v in read] for k in names}
        clock = lambda x: all(a < b for a, b in zip(x, x[1:]))  # a time or a counter
        moving = [k for k in names if min(line[k]) != max(line[k]) and not clock(line[k])]
        if not moving:
            raise UnreadableLog(f"nothing on {topic} ever changes, so it can't show who was driving")
        if len(moving) > MOST:
            raise UnreadableLog(f"{topic} has {len(moving)} numbers that change ({', '.join(moving[:8])}, ...). A drive command has at most {MOST}")
        for m, v in read:
            x = [v[k] for k in moving] + [0.0] * (MOST - len(moving))
            m.encoding, m.schema_name = "json", "geometry_msgs/Twist"
            m._body, m._body_tried = {"angular": dict(zip("xyz", x[:3])), "linear": dict(zip("xyz", x[3:]))}, True
            m.data = json.dumps(m._body).encode()
    log.own_commands = tuple(found)
