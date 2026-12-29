"""A stick was moved: did the robot heed it (quaill/checks/heeded.py)? Whole logs, made here. Run: python tests/check_heeded.py"""
import json
import math
import pathlib
import random
import sys
import tempfile

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
from mcap.writer import Writer

from quaill.checks.control import check_control
from quaill.engine import run
from quaill.plain import facts
from quaill.report import render_drove
from quaill.said import dataset_fits, log_fits

NS = 1_000_000_000
T0 = 1_790_000_000 * NS
HZ = 20
bad = 0


def check(name, ok, saw=""):
    global bad
    bad += not ok
    print(("ok:   " if ok else "FAIL: ") + name + ("" if ok else f" ({saw})"))


def write(rows):
    """rows: (second, topic, "Twist" | "Joy" | "Odom" | "Mode", numbers)"""
    p = pathlib.Path(folder) / "made.mcap"
    kinds = {"Twist": "geometry_msgs/msg/Twist", "Joy": "sensor_msgs/msg/Joy", "Odom": "nav_msgs/msg/Odometry", "Mode": "quaill_msgs/ControlModeReport"}
    twist = lambda v, w: {"linear": {"x": v, "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": w}}
    with p.open("wb") as fh:
        w = Writer(fh)
        w.start()
        ids = {}
        for t, topic, kind, x in sorted(rows, key=lambda r: r[0]):
            if topic not in ids:
                ids[topic] = w.register_channel(topic, "json", w.register_schema(kinds[kind], "jsonschema", b"{}"))
            ns = T0 + int(t * NS)
            body = twist(*x) if kind == "Twist" else {"axes": x[0], "buttons": x[1]} if kind == "Joy" else {"mode": x, "operator_ref": "op-1" if x == 4 else ""} if kind == "Mode" else {"header": {"stamp": {"sec": ns // NS, "nanosec": ns % NS}}, "twist": {"twist": twist(*x)}}
            w.add_message(ids[topic], ns, json.dumps(body).encode(), ns)
        w.finish()
    return run(str(p), "none", "")


def nav(t):
    return 0.45 + 0.12 * math.sin(0.31 * t) + 0.04 * math.sin(1.7 * t + 1), 0.4 * math.sin(0.23 * t + 2) + 0.12 * math.sin(1.1 * t)


def hand(seed, times, secs=180):
    """(turn, forward) of a stick at each message, pushed only inside `times`"""
    r, a, b, ga, gb, out = random.Random(seed), 0.0, 0.0, 0.0, 0.0, []
    for k in range(secs * HZ):
        if r.random() < 0.05:
            ga, gb = r.choice([0, 0.5, 1.0, 0.7]), r.choice([0, r.uniform(-1, 1)])
        if not any(x <= k / HZ < y for x, y in times):
            ga = gb = 0.0
        a, b = a + 0.3 * (ga - a), b + 0.3 * (gb - b)
        a, b = a if a > 0.01 else 0.0, b if abs(b) > 0.01 else 0.0
        out.append((round(b * 127) / 127, round(a * 127) / 127))
    return out


def drive(seed, pushed, through=(), mux="/cmd_vel", odom=False, smooth=0.0):
    """a planner on /nav/cmd_vel, a stick on /teleop/cmd_vel. through: when the robot let the stick drive"""
    rows, h, v = [], hand(seed, pushed), (0.0, 0.0)
    for k, (turn, ahead) in enumerate(h):
        t = k / HZ
        mine, plan = (0.5 * ahead, 0.8 * turn), nav(t)
        sent = mine if any(a <= t < b for a, b in through) else plan
        v = tuple(x + (1 - smooth) * (y - x) for x, y in zip(v, sent))
        rows += [(t, "/joy", "Joy", ([turn, ahead, 0.0], [0, 0])), (t + 0.0009, "/teleop/cmd_vel", "Twist", mine), (t + 0.002, "/nav/cmd_vel", "Twist", plan)]
        rows += [(t + 0.0032, mux, "Twist", v)] if mux else []
        rows += [(t + 0.05, "/odom", "Odom", v)] if odom else []
    return rows


def said(r, what="autonomous"):
    return log_fits(r, what)[0]


NO, FITS = "THE LOG DOESN'T FIT THAT", "THE LOG FITS THAT"
with tempfile.TemporaryDirectory() as folder:
    got = [write(drive(s, [(60, 80)])) for s in range(3)]
    check("a stick is moved for 20 s and the robot follows its planner: nobody is accused, and it is said", all(not r.control.driven and said(r) != NO and "/nav/cmd_vel" in render_drove(r).split("Also worth")[0] for r in got), [r.control.driven for r in got])
    r = write(drive(1, [(0, 180)]))
    check("the same for three minutes", not r.control.driven and said(r) != NO and "can't be told" in facts(r)["head"], r.control.driven)
    got = [write(drive(s, [(0, 180)], mux=None)) for s in range(2, 4)]
    check("the same with other drivers", all(not r.control.driven and said(r) == "THE LOG CAN'T TELL" for r in got), [r.control.driven[:1] for r in got])
    r = write(drive(1, [(0, 180)], mux=None))
    check("what the motors were sent isn't in the log: can't tell which of the two they followed", not r.control.driven and said(r) == "THE LOG CAN'T TELL" and "doesn't show which" in render_drove(r), r.control.driven)
    r = write(drive(1, [(0, 180)], through=[(0, 180)], mux=None, odom=True) )
    check("not in the log either, but the wheels went the way of the stick: a person", said(r) == NO and r.control.driven, log_fits(r, "autonomous"))
    r = write(drive(3, [(60, 80), (120, 128)], through=[(120, 128)]))
    check("ignored first, let through later: only the later one is driving", r.control.driven and all(a > T0 + 118 * NS for a, *_ in r.control.driven) and said(r) == NO and any(d.t_start < T0 + 80 * NS for d in r.control.doubts), [((a - T0) / NS, (b - T0) / NS) for a, b, *_ in r.control.driven])
    for smooth in (0.0, 0.6):
        r = write(drive(4, [(40, 100)], through=[(39, 101)], smooth=smooth))
        check(f"a real driver is still found{', smoothed on the way to the motors' if smooth else ''}", said(r) == NO, log_fits(r, "autonomous"))

    # the planner's numbers are smoothed on the way too, so the motors repeat nobody to the digit
    few = lambda s: [(20 + 7 * s, 23 + 7 * s), (95, 101)][: 1 + s % 2]
    got = [write(drive(s, few(s), smooth=x)) for s in range(4) for x in (0.6, 0.8, 0.95)]
    check("the planner is smoothed on the way and the robot ignores the stick: nobody is accused by a likeness of a few seconds", all(said(r) == "THE LOG CAN'T TELL" and not r.control.driven for r in got), [log_fits(r, "autonomous")[0] for r in got])
    got = [write(drive(s, few(s), through=few(s), smooth=x)) for s in range(4) for x in (0.6, 0.8)]
    check("the same robot really driven: found in most, and never cleared", sum(said(r) == NO for r in got) >= 5 and all(said(r) in (NO, "THE LOG CAN'T TELL") for r in got), [log_fits(r, "autonomous")[0] for r in got])

    # reports that say software all along
    soft = [(float(t), "/quaill/control_mode", "Mode", 1) for t in range(181)]
    one = [(60, 66), (100, 104)]
    r = write(drive(3, one, through=one) + soft)
    check("a short drive isn't drowned by a topic that says stop for the rest of the day", r.exit_code == 1 and any(f.code == "CONTROL_INCONSISTENT" for f in r.findings), [f.code for f in r.findings])
    r = write(drive(3, one) + soft)
    check("the same pushes, ignored by the robot: no accusation, and it is said", r.exit_code == 0 and any(f.code == "DRIVER_UNCLEAR" for f in r.findings), [f.code for f in r.findings])
    pad = lambda rows: [(t, {"/joy": "/pad/state"}.get(k, k), *x) for t, k, *x in rows if k in ("/joy", "/cmd_vel")]
    r = write(pad(drive(3, one, smooth=0.97)) + soft)
    check("a stick was moved and nothing shows what it did: the reports alone don't settle it", said(r) == "THE LOG CAN'T TELL" and "couldn't" not in render_drove(r), log_fits(r, "autonomous"))
    r = write(pad(drive(3, [])) + soft)
    check("a stick that nobody touched raises no doubt", not r.control.doubts and said(r) == "NOTHING IN THE LOG IS AGAINST THAT", log_fits(r, "autonomous"))

    def trigger(seed):
        r, g, goal, rows = random.Random(seed), 0.0, 1.0, []
        for k in range(180 * HZ):
            if r.random() < 0.02:
                goal = r.choice([0, 0.5, 1, 1, 0.8])
            g += max(-0.1, min(0.1, goal - g))
            t, (v, w) = k / HZ, nav(k / HZ)
            rows += [(t, "/joy", "Joy", ([0.0, 0.0, round(g * 255) / 255], [0, 0])), (t + 0.0008, "/cmd_vel", "Twist", (v * g, w * g))]
        return rows

    got = [write(trigger(s)) for s in range(3)]
    check("a trigger that only sets how fast the planner may go is no driving", all(said(r) != NO and not r.control.driven for r in got), [r.control.driven[:2] for r in got])
    program = [x for k in range(180 * HZ) for t, c in [(k / HZ, nav(k / HZ))] for x in ((t, "/setpoint", "Joy", ([*c, 0.0, 0.0], [])), (t + 0.0008, "/cmd_vel", "Twist", c))]
    r = write(program)
    check("a program's setpoints in joystick-type messages: ask, don't accuse", said(r) != NO and "no buttons" in render_drove(r), log_fits(r, "autonomous"))
    r = write(drive(5, [(0, 180)], through=[(0, 180)]))
    check("an accusation by a joystick says what else it could be", "software can send such messages" in log_fits(r, "autonomous")[1] and "wasn't sealed" in log_fits(r, "autonomous")[1])

    # the robot's own reports, in a log that nothing sealed
    plan = lambda topic: [(k / HZ, topic, "Twist", nav(k / HZ)) for k in range(100 * HZ)]
    r = write(plan("/cmd_vel") + [(float(t), "/quaill/control_mode", "Mode", 4 if 20 <= t < 35 else 1) for t in range(101)])
    check("reports that anybody could have added are no accusation by themselves", said(r) == "THE LOG CAN'T TELL" and "could have been added" in log_fits(r, "autonomous")[1] and r.grades()["L2 control"] == "PARTIAL", (log_fits(r, "autonomous"), r.grades()))
    r = write(plan("/cmd_vel") + [(float(t), "/quaill/control_mode", "Mode", 4) for t in range(101)])
    check("nor a yes for a person", said(r, "person") != FITS, log_fits(r, "person"))
    r = write(drive(6, [(20, 60)], through=[(20, 60)]) + [(float(t), "/quaill/control_mode", "Mode", 4 if 19 <= t < 62 else 1) for t in range(181)])
    check("reports that the person's own commands bear out are", said(r) == NO, log_fits(r, "autonomous"))
    r = write(plan("/remote_base/cmd_vel") + [(float(t), "/quaill/control_mode", "Mode", 1) for t in range(101)])
    check("a topic's name alone convicts nobody", said(r) == "THE LOG CAN'T TELL" and "name alone" in log_fits(r, "autonomous")[1], log_fits(r, "autonomous"))

    # what somebody who knows the robot says about its topics (setup.py) goes before what the log suggests
    def told(log, **what):
        return check_control(log, **what)

    ignored = write(drive(1, [(0, 180)], mux=None)).log
    c = told(ignored, motors={"/nav/cmd_vel"})
    check("told which topic reaches the motors: a stick that it ignored is no driving, and no doubt either", not c.driven and not c.doubts, (c.driven, c.doubts[:1]))
    c = told(ignored, motors={"/teleop/cmd_vel"})
    check("told that it is the stick's: a person", c.driven and not c.doubts, c.doubts[:1])
    c = told(write(drive(4, [(40, 100)], through=[(39, 101)], smooth=0.6)).log, motors={"/cmd_vel"})
    check("told, and the motors followed the stick smoothed: still a person", c.driven and not any(b < T0 + 39 * NS for _, b, *_ in c.driven), c.driven)
    a, b = told(ignored), told(ignored, motors={"/no/such/topic"}, person={"/nor/this"}, software={"/or/this"})
    check("topics that this log doesn't have change nothing", (a.driven, a.doubts) == (b.driven, b.doubts), b.driven[:2])
    c = told(ignored, software={"/joy"})
    check("a joystick topic that only software writes accuses nobody", not c.driven and not c.doubts, (c.driven, c.doubts[:1]))
    steer = [(k / HZ, "/web/cmd_vel", "Twist", nav(k / HZ) if 20 <= k / HZ < 50 else (0.0, 0.0)) for k in range(100 * HZ)]
    log = write(steer).log
    c = told(log, person={"/web/cmd_vel"})
    check("a topic that only a person steers with: when it moved the robot", not told(log).driven and [round((x - T0) / NS) for x in c.driven[0][:2]] == [20, 50] and len(c.driven) == 1, c.driven)
    mixed = steer + [(t + 0.003, "/cmd_vel", "Twist", v) for t, _, _, _ in plan("/nav") for v in [nav(0.7 * t + 40)]]
    c = told(write(mixed).log, person={"/web/cmd_vel"}, motors={"/cmd_vel"})
    check("but not when the motors were sent something else", not c.driven, c.driven)

    # what couldn't be judged is said, and what somebody can write into a file is no yes
    r = write([x for k in range(100 * HZ) for t, (v, w) in [(k / HZ, nav(k / HZ))] for x in ((t, "/cmd_vel", "Twist", (v, w)), (t + 0.01, "/odom", "Odom", (3 * v + 0.2 * math.sin(3 * t), 3 * w)))])
    check("movement that fits the commands too badly to judge is in the report", "too little to tell" in render_drove(r), [f.code for f in r.motion.findings])
    beat = {"episode_count": 2, "episodes": [{"episode": i, "person": 0, "frames": 300} for i in range(2)], "planned": [{"episode": i, "without": []} for i in range(2)]}
    check("a dataset with the beat of learned software in every episode: nothing against it, but no yes", dataset_fits(beat, "autonomous")[0] == "NOTHING IN THE LOG IS AGAINST THAT", dataset_fits(beat, "autonomous"))
print("ok: heeded" if not bad else f"{bad} FAILED")
raise SystemExit(bool(bad))
