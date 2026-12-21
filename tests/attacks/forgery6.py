"""Sixth forgery pass: topic names. The hidden-human check used to look only at topics named like *teleop* or *joy*,
so a robot whose human topic is called /assist/cmd_vel passed. The checker now follows the commands themselves
(quaill/checks/trace.py). Half of the rows are honest robots that must not be accused.

Run from the repository root:  python tests/attacks/forgery6.py
Writes results-forgery6.json next to this file; logs go to out/.
"""
import pathlib
import random
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import attacklib as A
from quaill import gen as G

T = A.Table()
A.OUT.mkdir(parents=True, exist_ok=True)
TWIST = G.GEN_MSG_DEFS["/cmd_vel"]
HEADER = "=" * 80 + "\nMSG: std_msgs/Header\nbuiltin_interfaces/Time stamp\nstring frame_id\n" + G.TIME_DEF
JOY = ("sensor_msgs/msg/Joy", "std_msgs/Header header\nfloat32[] axes\nint32[] buttons\n" + HEADER)
STAMPED = ("geometry_msgs/msg/TwistStamped", "std_msgs/Header header\ngeometry_msgs/Twist twist\n" + HEADER + "=" * 80 + "\nMSG: geometry_msgs/Twist\n" + TWIST[1])
for t in ("/assist/cmd_vel", "/auto/cmd_vel", "/cmd_vel_raw", "/cmd_vel_echo"):
    G.GEN_MSG_DEFS[t] = TWIST
G.GEN_MSG_DEFS["/joy"] = JOY
G.GEN_MSG_DEFS["/stamped/assist"] = STAMPED
plain = G.delivery_records
HUMAN, OUT = "/teleop/cmd_vel", "/cmd_vel"
NS = 1_000_000_000


def build(name, change, defect, enc, container="mcap"):
    def records(*a, **k):
        R = change(plain(*a, **k))
        R.sort(key=lambda r: (r.t, r.order))
        return R

    G.delivery_records = records
    try:
        return G.generate(str(A.OUT / (name + ("" if container != "mcap" else ".mcap"))), defect=defect, encoding=enc, container=container)
    finally:
        G.delivery_records = plain


def renamed(R, to="/assist/cmd_vel"):
    return [G.Rec(r.t, r.order, to if r.topic == HUMAN else r.topic, r.payload) for r in R]


def with_autonomy_recorded(R):
    """/auto/cmd_vel is in the bag as well, and keeps publishing its own wishes while a human drives."""
    rng, busy, out = random.Random(7), {r.t for r in R if r.topic == HUMAN}, renamed(R)
    for r in R:
        if r.topic == OUT:
            p = r.payload if r.t not in busy else {"linear": {"x": 0.8, "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": round(rng.uniform(0.5, 0.9), 4)}}
            out.append(G.Rec(r.t, 1, "/auto/cmd_vel", p))
    return out


def relay_only(R):
    """Everything passes one mux topic; the human's own topic was not recorded."""
    return [r for r in R if r.topic != HUMAN] + [G.Rec(r.t, 1, "/cmd_vel_raw", r.payload) for r in R if r.topic == OUT]


def relay_and_human(R):
    return renamed(R) + [G.Rec(r.t, 1, "/cmd_vel_raw", r.payload) for r in R if r.topic == OUT]


def echoed(R):
    """A driver repeats every final command 40 ms later on a feedback topic."""
    return renamed(R) + [G.Rec(r.t + 40_000_000, 3, "/cmd_vel_echo", r.payload) for r in R if r.topic == OUT]


def late(R):
    """The human's command reaches the motors 150 ms after it was sent."""
    return [G.Rec(r.t - 150_000_000, 1, "/assist/cmd_vel", r.payload) if r.topic == HUMAN else r for r in R]


def stamped(R):
    return [G.Rec(r.t, 1, "/stamped/assist", {"header": {"stamp": G.stamp(r.t), "frame_id": ""}, "twist": r.payload}) if r.topic == HUMAN else r for r in R]


def unused_human(R):
    """An honest robot: the operator fiddles with the stick during autonomy, but the arbiter does not forward it."""
    rng, t0 = random.Random(3), R[0].t
    return renamed(R) + [G.Rec(t0 + int((400 + k / 5) * NS), 1, "/assist/cmd_vel", {"linear": {"x": 0.3, "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": round(rng.uniform(0.2, 0.4), 3)}}) for k in range(100)]


def smoothed(R):
    """Every number changes on the way to the motors, the shape does not."""
    out = []
    for r in renamed(R):
        if r.topic == OUT and r.payload["linear"]["x"] == 0.3:
            r = G.Rec(r.t, r.order, r.topic, {"linear": {"x": 0.21, "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": round(r.payload["angular"]["z"] * 0.6, 4)}})
        out.append(r)
    return out


def mixed(R):
    """The human's commands are added to somebody else's: neither the numbers nor the shape survive."""
    rng, out = random.Random(5), []
    for r in renamed(R):
        if r.topic == OUT and r.payload["linear"]["x"] == 0.3:
            r = G.Rec(r.t, r.order, r.topic, {"linear": {"x": round(rng.uniform(0, 0.6), 3), "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": round(r.payload["angular"]["z"] + rng.uniform(-0.8, 0.8), 4)}})
        out.append(r)
    return out


def idle_joystick(R):
    """/joy at 5 Hz with nobody touching it: the axes never change, the header stamp always does."""
    return R + [G.Rec(r.t, 1, "/joy", {"header": {"stamp": G.stamp(r.t), "frame_id": "joy"}, "axes": [0.0, 0.0, 1.0], "buttons": [0, 0]}) for r in R if r.topic == OUT]


def caught(r):
    return "OK" if r["exit"] == 1 and "CONTROL_INCONSISTENT" in r["fails"] and not r["traceback"] else "BUG"


def quiet(r):
    return "OK" if r["exit"] == 0 and not r["fails"] and not r["traceback"] else "BUG"


def row(name, label, change, defect, enc, judge, expected, container="mcap"):
    info = build(f"f6-{name}-{enc}", change, defect, enc, container)
    r = A.verify(info["path"], witness=info["witness"], pubkey=info["pubkey"])
    T.add(f"{label} [{enc}{'' if container == 'mcap' else ', ' + container}]", expected, r, judge(r))


H = "hidden-teleop"
for enc in ("json", "cdr"):
    for name, label, change in (
        ("renamed", "hidden human, topic renamed", renamed),
        ("auto", "hidden human, renamed, autonomy's own topic recorded too", with_autonomy_recorded),
        ("relay", "hidden human, renamed, behind a relay topic", relay_and_human),
        ("echo", "hidden human, renamed, output echoed by the driver", echoed),
        ("late", "hidden human, renamed, forwarded 150 ms late", late),
        ("stamped", "hidden human, renamed, TwistStamped input", stamped),
    ):
        row(name, label, change, H, enc, caught, "CONTROL_INCONSISTENT fail, exit 1")
    for name, label, change in (
        ("ok-renamed", "HONEST renamed topic", renamed),
        ("ok-auto", "HONEST autonomy's own topic recorded too", with_autonomy_recorded),
        ("ok-relay", "HONEST relay topic with the human's input", relay_and_human),
        ("ok-echo", "HONEST output echoed by the driver", echoed),
        ("ok-unused", "HONEST operator input that is never forwarded", unused_human),
        ("ok-joy", "HONEST idle joystick, stamped messages", idle_joystick),
    ):
        row(name, label, change, None, enc, quiet, "no fail, exit 0")
    row("gap-relay", "GAP hidden human, only a shared relay recorded", relay_only, H, enc, lambda r: "DESIGN-GAP" if r["exit"] == 0 and "COMMAND_SOURCE_SHARED" in r["codes"] else "BUG", "not caught, and the report says why")
    row("smooth", "hidden human, renamed, commands scaled down on the way", smoothed, H, enc, lambda r: "OK" if r["exit"] == 0 and "CONTROL_SUSPECT" in r["codes"] else "BUG", "CONTROL_SUSPECT warning, exit 0: similar is not identical")
    row("ok-smooth", "HONEST commands scaled down on the way", smoothed, None, enc, lambda r: "OK" if quiet(r) == "OK" and "CONTROL_SUSPECT" not in r["codes"] else "BUG", "no warning")
    row("gap-mixed", "GAP hidden human, renamed, mixed with other commands", mixed, H, enc, lambda r: "DESIGN-GAP" if r["exit"] == 0 and "OPERATOR_INPUT_UNTRACED" in r["codes"] else "BUG", "not caught, and the report says so")
row("sqlite", "hidden human, topic renamed", renamed, H, "cdr", caught, "CONTROL_INCONSISTENT fail, exit 1", "rosbag2-sqlite")
T.dump("forgery6")
