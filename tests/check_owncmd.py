"""python tests/check_owncmd.py   Commands in a message type of the robot maker's own: named, never guessed, and read once somebody points at them."""
import math, random, struct, sys, tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from mcap.writer import Writer
from quaill.checks.owncmd import candidates
from quaill.engine import run
from quaill.report import render_drove

bad = 0


def check(name, ok, saw=""):
    global bad
    bad += not ok
    print("ok   " if ok else "FAIL ", name, "" if ok else str(saw)[:400])


NS, R = 10**9, random.Random(3)
DEF = "std_msgs/Header header\nfloat32 forward\nfloat32 turn\nuint32 count\nstring source\n" + "=" * 80 + "\nMSG: std_msgs/Header\nbuiltin_interfaces/Time stamp\nstring frame_id\n" + "=" * 80 + "\nMSG: builtin_interfaces/Time\nint32 sec\nuint32 nanosec\n"


def dead(x):
    """what a joystick driver makes of it: 127 steps, and nothing within a tenth of the middle"""
    s = round(x * 127) / 127
    return 0.0 if abs(s) < 0.1 else math.copysign((abs(s) - 0.1) / 0.9, s)


def stick(n):
    """a joystick with 127 steps to each side, pushed about by a hand"""
    out, a, b, x, y = [], 0.0, 0.0, 0.0, 0.0
    for i in range(n):
        if i % 40 == 0:
            a, b = R.choice([0, R.uniform(-1, 1)]), R.choice([0, 0, R.uniform(-1, 1)])
        x, y = x + 0.12 * (a - x), y + 0.12 * (b - y)
        out.append((0.8 * dead(x), 1.5 * dead(y)))
    return out


planner = lambda n: [(0.4 + 0.3 * math.sin(i / 71) + R.gauss(0, 0.01), 0.5 * math.sin(i / 37) + R.gauss(0, 0.01)) for i in range(n)]


def mcap(path, rows, topic="/base/drive_cmd", kind="acme_msgs/msg/DriveInput"):
    with open(path, "wb") as f:
        w = Writer(f)
        w.start("ros2")
        c = w.register_channel(topic, "cdr", w.register_schema(kind, "ros2msg", DEF.encode()))
        for i, (v, t) in enumerate(rows):
            at = 1_780_000_000 * NS + i * NS // 20
            w.add_message(c, at, b"\0\1\0\0" + struct.pack("<iII", at // NS, at % NS, 1) + b"\0" + bytes(3) + struct.pack("<ffI", v, t, i) + struct.pack("<I", 5) + b"wifi\0", at)
        w.finish()
    return str(path)


def bag(path, rows, topic="/base/drive_cmd"):
    from rosbags.rosbag1 import Writer as Bag
    from rosbags.typesys import Stores, get_types_from_msg, get_typestore

    st, kind = get_typestore(Stores.ROS1_NOETIC), "acme_msgs/msg/DriveInput"
    st.register(get_types_from_msg("Header header\nfloat32 forward\nfloat32 turn\nuint32 count\nstring source\n", kind))
    with Bag(path) as w:
        c = w.add_connection(topic, kind, typestore=st)
        for i, (v, t) in enumerate(rows):
            at = 1_780_000_000 * NS + i * NS // 20
            m = st.types[kind](st.types["std_msgs/msg/Header"](i, st.types["builtin_interfaces/msg/Time"](at // NS, at % NS), ""), v, t, i, "wifi")
            w.write(c, at, st.serialize_ros1(m, kind))
    return str(path)


with tempfile.TemporaryDirectory() as td:
    td = Path(td)
    for name, make in (("ROS 2", mcap), ("ROS 1", bag)):
        end = ".mcap" if make is mcap else ".bag"
        p, q = make(td / ("person" + end), stick(4000)), make(td / ("software" + end), planner(4000))
        r = run(p, "none", "")
        text = render_drove(r)
        check(f"{name}: a type that isn't known is named, not judged", "CAN'T TELL" in text and "/base/drive_cmd" in text and "--commands base/drive_cmd" in text, text)
        for topic in ("/base/drive_cmd", "base/drive_cmd"):
            text = render_drove(run(p, "none", "", commands=[topic]))
            check(f"{name}: pointed at as {topic}, its joystick is recognized", "A PERSON WAS PROBABLY DRIVING" in text, text)
        text = render_drove(run(q, "none", "", commands=["/base/drive_cmd"]))
        check(f"{name}: a planner's own type is no person", "NO SIGN OF A PERSON" in text, text)
    whole = [m.hash for m in run(p, "none", "").log.messages]
    check("the messages' own hashes stay what they were", [m.hash for m in run(p, "none", "", commands=["/base/drive_cmd"]).log.messages] == whole)
    r = run(p, "none", "", commands=["/nothing"])
    check("a topic that isn't there is refused, with the ones that may be meant", r.error and "/base/drive_cmd" in r.error, r.error)
    r = run(mcap(td / "still.mcap", [(0.5, 0.0)] * 300), "none", "", commands=["/base/drive_cmd"])
    check("one that never changes is refused", r.error and "ever changes" in r.error, r.error)
    r = run(mcap(td / "state.mcap", planner(300), "/base/drive_status", "acme_msgs/msg/DriveStatus"), "none", "")
    check("a status isn't offered as a command", candidates(r.log) == [], candidates(r.log))
print("\nowncmd ok" if not bad else f"\n{bad} FAILED")
sys.exit(bool(bad))
