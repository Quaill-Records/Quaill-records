"""The movement check (quaill/checks/motion.py) on made-up drives with the habits of a real one: odometry arrives up to
seconds late, motors ramp, wheels are noisy. Run: python tests/check_motion.py
"""
import pathlib
import random
import struct
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
from quaill.checks.motion import check_motion, measured_motion
from quaill.mcapio import LogFile, Msg

NS = 1_000_000_000
T0 = 1_700_000_000 * NS


def twist(v, w):
    return b"\x00\x01\x00\x00" + struct.pack("<6d", v, 0, 0, 0, 0, w)


def odom(t, v, w, frame=b"odom\0", child=b"base_footprint\0"):
    b = struct.pack("<iII", t // NS, t % NS, len(frame)) + frame
    b += b"\0" * (-len(b) % 4) + struct.pack("<I", len(child)) + child
    b += b"\0" * (-len(b) % 8) + struct.pack("<43d", *([0.0] * 43)) + struct.pack("<42d", v, 0, 0, 0, 0, w, *([0.0] * 36))
    return b"\x00\x01\x00\x00" + b


def drive(hide=None, push=None, late=False, clock=0, scale=1.0, stop_at=None, frame=b"odom\0", seed=1, stick=None):
    """60 s at 10 Hz commands / 25 Hz odometry. hide: commands not recorded; push: something else moves the robot."""
    from quaill.inputs import TYPE_DEFS

    rng, msgs = random.Random(seed), []
    plan = []
    v = w = 0.0
    for k in range(600):
        if k % 40 == 0:
            v, w = rng.choice([0.0, 0.2, 0.5]), rng.choice([-0.6, 0.0, 0.6])
        plan.append((v, w))
    if stop_at is not None:
        plan = [(0.4, 0.0)] * 600

    def add(topic, t, typ, data):
        text = TYPE_DEFS.get(typ)
        msgs.append(Msg(topic, t, t, 0, "", data if "Twist" in typ else None, "cdr", typ, "ros2msg" if text else None, text.encode() if text else None, measured_motion("cdr", typ, data)))

    for k, (v, w) in enumerate(plan):
        t = k / 10
        if (hide and hide[0] <= t < hide[1]) or (stop_at is not None and stop_at[0] <= t < stop_at[1]):
            continue
        add("/cmd_vel", T0 + int(t * NS), "geometry_msgs/msg/Twist", twist(v, w))
        if stick and stick[0] <= t < stick[1]:
            add("/stick", T0 + int(t * NS), "geometry_msgs/msg/Twist", twist(v, w))
    mv = mw = 0.0
    for k in range(1500):
        t = k / 25
        gv, gw = plan[max(0, int((t - 0.1) * 10))]
        if push and push[0] <= t < push[1]:
            gv, gw = 0.8, 0.0
        mv += (gv - mv) * 0.35
        mw += (gw - mw) * 0.35
        delay = 0.02 + (rng.random() * 3 if late and rng.random() < 0.5 else 0)
        add("/odom", T0 + int((t + delay) * NS), "nav_msgs/msg/Odometry", odom(T0 + clock + int(t * NS), scale * mv + rng.gauss(0, 0.005), scale * mw + rng.gauss(0, 0.02), frame))
    msgs.sort(key=lambda m: m.log_time)
    from collections import Counter

    return LogFile(path="x", size=0, sha256="", magic_ok=True, finalized=True, has_summary=True, library="", profile="", messages=msgs, topic_counts=Counter(m.topic for m in msgs), read_error=None)


bad = 0


def expect(name, codes, **kw):
    global bad
    r = check_motion(drive(**kw))
    got = [f.code for f in r.findings]
    ok = got == codes
    bad += not ok
    print("ok:" if ok else "FAIL:", name, "->", got or "nothing to report", f"(explained {r.explained:.0%})" if r.explained is not None else "")


for s in range(1, 21):
    r = check_motion(drive(seed=s, late=s % 2 == 0))
    if r.findings or not r.explained:
        bad += 1
        print("FAIL: honest drive, seed", s, [f.message for f in r.findings], r.explained)
print("ok: 20 honest drives, half of them with odometry up to 3 s late" if not bad else "")
expect("odometry clock 2 h off the recorder's", [], clock=7200 * NS, late=True)
expect("odd frame name lengths", [], frame=b"robot_7/odom\0")
expect("something else moves the robot for 5 s", ["MOTION_UNEXPLAINED"], push=(30, 35))
expect("same, with late odometry", ["MOTION_UNEXPLAINED"], push=(30, 35), late=True)
r = check_motion(drive(push=(45, 50), stick=(10, 30)))
ok = r.command_topic == "/cmd_vel" and [f.code for f in r.findings] == ["MOTION_UNEXPLAINED"]
bad += not ok
print("ok:" if ok else "FAIL:", "an input that covers part of the drive is not taken for the motors' topic ->", r.command_topic)
expect("steady drive, commands silent for 6 s", ["MOTION_WITHOUT_COMMANDS"], stop_at=(20, 26))
expect("speeds in other units: nothing is claimed", ["MOTION_NOT_COMPARABLE"], scale=3.0)
m = drive()
for x in m.messages:  # most of the commands are set to zero afterwards
    if x.topic == "/cmd_vel" and x.log_time > T0 + 15 * NS:
        x.data = twist(0.0, 0.0)
r = check_motion(m)
ok = "MOTION_WHILE_STOPPED" in [f.code for f in r.findings]
bad += not ok
print("ok:" if ok else "FAIL:", "commands blanked for most of the drive: said that it moved while told to stop ->", [f.code for f in r.findings])
hit = sum(any(f.code.startswith("MOTION_") for f in check_motion(drive(hide=(16, 24), seed=s)).findings) for s in range(1, 21))
print(f"{'ok' if hit >= 17 else 'FAIL'}: 8 s of commands missing, noticed in {hit}/20 drives (a robot standing still leaves nothing to notice)")
bad += hit < 17
assert measured_motion("cdr", "nav_msgs/msg/Odometry", b"\x00\x01\x00\x00junk") is None
print("ok: motion" if not bad else f"{bad} FAILED")
raise SystemExit(bool(bad))
