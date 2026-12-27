"""Does each message still go by the description it was sealed with?

The chain seals the bytes of a message and its topic. How to read those bytes (the type's name and its list of fields)
stands beside them in the file, unsealed. Whoever rewrites that list changes what the bytes seem to say and breaks no
link: "uint8 mode" turned into "bool mode" makes a human's 4 read as 1, autonomous.

So: Quaill Records' own channels are always read by the built-in definitions (mcapio.py), standard ROS types by the standard
ones, and a file that describes them otherwise is reported. What stays open: a type of the robot's own has no definition
here to compare with. Only a recorder that also seals the types can close that.
"""
from __future__ import annotations

import fnmatch
import struct
from functools import lru_cache
from pathlib import Path

from ..findings import NS, Finding, fmt_rel
from ..mcapio import OWN_DEFS, cdr_decoder, cdr_encoder, fields_of, is_cdr, own_body, to_plain, words_of
from .trace import MAX_BYTES

OPERATOR_PATTERNS = ("*teleop*", "*joy*", "*remote*", "*manual*", "*operator*")  # as in control.py
TWIST = "geometry_msgs/msg/Twist"
JOY = "sensor_msgs/msg/Joy"  # an untouched joystick doesn't count as a hand, so a command could hide behind this name too
TWIST_BYTES = 52  # four bytes of header and six numbers
MIN_SAME = 5  # different commands found under another type's name before the name is doubted
WORDS = ("sensor_msgs/", "diagnostic_msgs/", "std_msgs/String", "std_msgs/msg/String")  # types that control.py takes for something that doesn't drive


def is_word_type(schema_name: str | None) -> bool:
    return bool(schema_name) and schema_name.startswith(WORDS) and not schema_name.endswith("/Joy")


def worth_a_look(topic: str, encoding: str, schema_name: str | None, data: bytes) -> bool:
    """keep these bytes too: a command may hide here behind another type's name"""
    if encoding == "ros1" or not is_cdr(data):
        return False
    return len(data) == TWIST_BYTES or (len(data) <= MAX_BYTES and is_word_type(schema_name) and any(fnmatch.fnmatch(topic.lower(), p) for p in OPERATOR_PATTERNS))


def only_looked_at(m) -> bool:
    """kept for the look above and for nothing else: not being able to decode it is no news"""
    from ..inputs import may_drive

    return m.topic not in OWN_DEFS and worth_a_look(m.topic, m.encoding, m.schema_name, m.data) and not may_drive(m.encoding, m.schema_name, m.data)


@lru_cache(maxsize=None)
def _standard(name: str) -> str | None:
    from rosbags.typesys import Stores, get_typestore

    try:
        return get_typestore(Stores.ROS2_JAZZY).generate_msgdef(name if "/msg/" in name else name.replace("/", "/msg/", 1), ros_version=2)[0]
    except Exception:
        return None


def fits(schema_name: str, data: bytes) -> bool:
    """can these bytes be a message of that standard type? True when there is no telling"""
    if schema_name.endswith("/String"):
        n = struct.unpack_from("<I", data, 4)[0] if len(data) >= 8 else -1
        return 0 <= len(data) - 8 - n <= 7 and (n == 0 or data[7 + n] == 0)
    text = _standard(schema_name)
    if text is None:  # a name in ROS's own packages that ROS doesn't have
        return not schema_name.startswith(("sensor_msgs/", "diagnostic_msgs/"))
    try:
        back = cdr_encoder(schema_name, text)(cdr_decoder(schema_name, text.encode())(data))
    except Exception:
        return False
    return abs(len(back) - len(data)) <= 7


def _six(data: bytes) -> tuple | None:
    v = struct.unpack_from("<6d" if data[1] & 1 else ">6d", data, 4)
    return v if any(v) and all(x == x and abs(x) < 1e3 and (x == 0 or abs(x) > 1e-9) for x in v) else None


def check_beside(log) -> list[Finding]:
    """What travels in the same file without being a message, and so without a link."""
    from ..inputs import beside_messages

    found = [x for path, _, _ in log.files if path.lower().endswith(".mcap") for x in beside_messages(Path(path))]
    F = []
    for kind, severity in (("attachment", "warn"), ("metadata", "info")):
        names = [n or "(no name)" for k, n in found if k == kind]
        if names:
            F.append(Finding("NOT_IN_CHAIN", "L1", severity, f"{len(names)} {kind}{'s' if kind == 'attachment' and len(names) > 1 else ''} in the file ({', '.join(names[:5])}{', ...' if len(names) > 5 else ''}): the chain covers messages only, so a change to {'them' if len(names) > 1 else 'it'} would not be noticed"))
    return F


def check_described(log, chained: bool) -> list[Finding]:
    """Findings, and the messages put right: after this, body() reads each one as what it is."""
    from ..inputs import TYPE_DEFS

    F: list[Finding] = []
    start = log.start
    groups: dict[tuple, list] = {}
    for m in log.messages:
        groups.setdefault((m.topic, m.encoding, m.schema_name, m.schema_encoding, m.schema_data), []).append(m)
    at = lambda ms: f"{len(ms)} message(s) on {ms[0].topic}, {fmt_rel(ms[0].log_time, start)} to {fmt_rel(ms[-1].log_time, start)}"
    span = lambda ms: (ms[0].log_time, ms[-1].log_time)
    twists, odd, words = set(), [], []
    for (topic, encoding, name, how, text), ms in groups.items():
        if topic in OWN_DEFS:
            own, ours = OWN_DEFS[topic]
            first = next((m for m in ms if m.data), None)
            wrong = []
            if first and is_cdr(first.data) != (encoding == "cdr") and own_body(topic, first.data) is not None:
                wrong.append(f"the file calls their encoding {encoding or 'nothing'}")
            if encoding == "cdr" and name and words_of(name) != words_of(own):
                wrong.append(f"the file calls them {name}, not {own}")
            if encoding == "cdr" and how == "ros2msg" and text and not fields_of(ours, text):
                wrong.append("the list of fields that the file gives for them is not the one that this channel has")
            if wrong:
                F.append(Finding("DESCRIPTION_CHANGED", "L1", "fail", f"{at(ms)}: {'; '.join(wrong)}. The chain seals a message's bytes, not its description, so somebody may have changed what the reports seem to say, or this recorder uses a layout of its own. They were read here by the built-in definition", *span(ms)))
            continue
        plain = name if not name or "/msg/" in name else name.replace("/", "/msg/", 1)
        if encoding == "cdr" and plain in TYPE_DEFS:  # always by the standard definition: the file's own may be empty, stop early or hide a second one
            for m in ms:
                m.schema_encoding, m.schema_data = "ros2msg", TYPE_DEFS[plain].encode()
                m.schema_name = plain
        if encoding == "cdr" and how == "ros2msg" and text and plain in TYPE_DEFS and not fields_of(TYPE_DEFS[plain], text, True):
            F.append(Finding("DESCRIPTION_CHANGED", "L1", "fail" if chained else "warn", f"{at(ms)}: the file calls them {name} and gives another list of fields for it than ROS does. Somebody changed the description, or this robot has a type of its own under a standard name. They were read here by the standard definition", *span(ms)))
        elif encoding != "ros1" and (is_word_type(name) or plain == JOY) and any(fnmatch.fnmatch(topic.lower(), p) for p in OPERATOR_PATTERNS):
            words.append((name, ms))
        if encoding != "json" and plain == TWIST:
            twists |= {m.data[4:] for m in ms if m.data and len(m.data) == TWIST_BYTES and _six(m.data)}
        elif any(m.data and len(m.data) == TWIST_BYTES for m in ms):
            odd.append((topic, name, ms))
    # A motion command under another type's name: the robot's command topic repeats what its inputs sent, byte for byte.
    for topic, name, ms in odd:
        cut = [m for m in ms if m.data and len(m.data) == TWIST_BYTES and is_cdr(m.data)]
        told = {m.data[4:] for m in cut if _six(m.data)}
        if len(told & twists) >= MIN_SAME and len(told & twists) >= 0.5 * len(told):
            F.append(Finding("DESCRIPTION_CHANGED", "L1", "warn", f"{at(cut)}: the file calls them {name}, but they hold the same bytes as the motion commands on another topic ({len(told & twists)} different ones). The type's name was changed, or the robot has a type of its own with the same six numbers. They were read here as motion commands", *span(cut)))
            for m in cut:
                m.encoding, m.schema_name, m.schema_encoding, m.schema_data = "cdr", TWIST, "ros2msg", TYPE_DEFS[TWIST].encode()
    for name, ms in words:
        lie = [m for m in ms if m.schema_name in (name, JOY) and m.data and is_cdr(m.data) and (not fits(name, m.data) or (len(m.data) == TWIST_BYTES and _six(m.data)))]  # a real stamp never reads as a sane number
        if lie:
            F.append(Finding("DESCRIPTION_CHANGED", "L1", "warn", f"{at(lie)}: the file calls them {name}, but their bytes can't be that, or ROS has no such type. The type's name was changed, or the sender is broken. They count as commands here, because of the topic's name", *span(lie)))
            for m in lie:
                m.schema_name, m.schema_data = "unknown", None
    return F
