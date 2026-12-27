"""A second arm in somebody's hands that the robot copied (quaill/checks/leadarm.py). Simulated; run: python tests/check_leadarm.py"""
import json
import math
import pathlib
import random
import struct
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
from quaill.checks.leadarm import arm_row, held_arms
from quaill.mcapio import ros1_command

MS = 1_000_000
SEEDS = 5


def path(r, n):
    """smooth moves of six joints, with stops; 100 a second"""
    out, p = [], [r.uniform(-1, 1) for _ in range(6)]
    while len(out) < n:
        q, m = [x + r.uniform(-0.5, 0.5) for x in p], r.randint(80, 250)
        out += [[a + (b - a) * (10 * (s := i / m) ** 3 - 15 * s**4 + 6 * s**5) for a, b in zip(p, q)] for i in range(m)]
        p = q
        out += [p] * r.randint(0, 120)
    return out[:n]


def arm(P, r, late=0, lag=0.0, mirror=(1,) * 6, motors=True, geared=True, names=()):
    """what an arm that is sent P reports: position, speed and force, each with sensor jitter. The force holds it up against
    gravity; its own motors also push along with the motion (motors), which shows unless the sensor sits behind the gears"""
    out, x = [], list(P[0])
    before = [a * m for a, m in zip(x, mirror)]
    for i in range(len(P)):
        x = [a + (b - a) * (1 - lag) for a, b in zip(x, P[max(0, i - late)])]
        y = [a * m for a, m in zip(x, mirror)]
        v = [(a - b) * 100 + r.gauss(0, 0.004) for a, b in zip(y, before)]
        before = y
        out.append((i * 10 * MS + r.randint(0, MS), tuple(a + r.gauss(0, 2e-4) for a in y), tuple(v), tuple(r.gauss(0, 0.1) + 1.5 * math.sin(p) + (motors and geared) * (0.8 * math.tanh(20 * a) + 0.3 * a) for p, a in zip(y, v)), names))
    return out


def passed_on(A, size=1.0, shift=0.0, smooth=0.0):
    """commands made from an arm's readings, as a teleoperation node does"""
    out, x = [], list(A[0][1])
    for t, pos, *_ in A:
        x = [smooth * p + (1 - smooth) * q for p, q in zip(x, pos)]
        out.append((t + 2 * MS, tuple(size * v + shift for v in x), (), ()))
    return out


def clean(P, late=0, t=0):
    return [(i * 10 * MS + t, tuple(P[max(0, i - late)]), (), ()) for i in range(len(P))]


def person(r, P, late=5, lag=0.8, **how):
    a = arm(P, r, motors=False)
    c = passed_on(a, **how)
    return {"a": a, "b": arm([x[1] for x in c], r, late, lag), "c": c}


def software(r, P, late, lag=0.8, first=True, second=True, mirror=(1,) * 6):
    T = {"a": arm(P, r, 3, 0.8), "b": arm(P, r, late, lag, mirror)}
    T |= {"c1": clean(P)} if first else {}
    return T | ({"c2": clean(P, max(0, late - 3), MS)} if second else {})


def late_takeover(r, P):
    S = path(r, 18000)
    a = arm([S[-1]] * 18000 + path(r, 2000), r, motors=False)
    c = clean(S) + passed_on(a)[18000:]
    return {"a": a, "b": arm([x[1] for x in c], r, 5, 0.8), "c": c}


def copied_back(r, P):
    a = arm(P, r, 3, 0.8)
    return {"a": a, "b": arm([x[1] for x in a], r, 5, 0.8), "c": passed_on(a), "c1": clean(P)}


def motorised(r, P):
    b = arm(P, r, 5, 0.8)
    return {"a": arm([x[1] for x in b], r, 3, 0.5), "b": b, "c": clean(P)}


def rounded(r, P):
    T = software(r, [[y / 4 for y in x] for x in P], 15)
    return {k: [(x[0], tuple(round(v, 3) for v in x[1]), *x[2:]) for x in v] for k, v in T.items()}


def unrecorded(r, P, **how):
    """the robot is sent the held arm's readings, but those commands are not in the log"""
    T = person(r, P, **how)
    return {"a": T["a"], "b": T["b"]}


def more_joints(r, P):
    """as above, and the robot lists its wheels and a neck before the arm"""
    T = unrecorded(r, P)
    ours, theirs = tuple(f"joint{i}" for i in range(1, 7)), ("wheel_left", "wheel_right", "neck", *(f"arm_joint{i}" for i in range(1, 7)))
    wide = lambda v: tuple(r.gauss(0, 1e-4) for _ in range(3)) + v
    return {"a": [(*x[:4], ours) for x in T["a"]], "b": [(x[0], wide(x[1]), wide(x[2]), wide(x[3]), theirs) for x in T["b"]]}


def hardly_moves(r, P):
    """software nudges the first arm three times and nothing else; too little to see its motors at work"""
    still = [[p + 0.06 * (300 * k + 400 < i < 300 * k + 430) for p in P[0]] for i, k in ((i, min(2, max(0, (i - 400) // 300))) for i in range(len(P)))]
    a = arm(still, r)
    c = passed_on(a)
    return {"a": a, "b": arm([x[1] for x in c], r, 5, 0.8), "c": c}


def one_arm_twice(r, P):
    """one robot arm, published once with the friction taken out of its forces and again 40 ms later as it is"""
    b = arm(P, r, 5, 0.8)
    return {"a": [(x[0], x[1], x[2], tuple(1.5 * math.sin(p) + r.gauss(0, 0.1) for p in x[1]), ()) for x in b], "b": [(x[0] + 40 * MS, *x[1:]) for x in b]}


def sign(T, how):
    """the same log from robots that report their force another way"""
    return {k: [(*x[:3], tuple(how(f) for f in x[3]), *x[4:]) for x in v] for k, v in T.items()}


STORIES = {  # name: (somebody held arm a, the log)
    "PERSON, readings passed on": (True, person),
    "PERSON, quick robot": (True, lambda r, P: person(r, P, 2, 0.5)),
    "PERSON, slow robot": (True, lambda r, P: person(r, P, 20, 0.92)),
    "PERSON, readings scaled and shifted": (True, lambda r, P: person(r, P, size=0.5, shift=0.3)),
    "PERSON, readings smoothed": (True, lambda r, P: person(r, P, smooth=0.9)),
    "PERSON takes over for 20 s after 3 minutes": (True, late_takeover),
    "PERSON, the robot's commands not recorded": (True, unrecorded),
    "PERSON, the same with a robot that has more joints": (True, more_joints),
    "HONEST software moves the first arm unrecorded, the robot is sent its readings": (False, lambda r, P: {**(T := person(r, P)), "a": [(*x[:3], y[3], ()) for x, y in zip(T["a"], arm(P, r))]}),
    "HONEST the same, an arm that hardly moves": (False, hardly_moves),
    "HONEST one arm published twice, the first time without friction": (False, one_arm_twice),
    "HONEST both arms measure behind the gears, no commands logged": (False, lambda r, P: {"a": arm(P, r, 3, 0.8, geared=False), "b": arm(P, r, 15, 0.8, geared=False)}),
    "HONEST the first arm's force has its sign turned round": (False, lambda r, P: sign(copied_back(r, P), lambda f: -f)),
    "HONEST both arms and the echo measured behind the gears": (False, lambda r, P: {"a": (a := arm(P, r, 3, 0.8, geared=False)), "b": arm([x[1] for x in a], r, 5, 0.8, geared=False), "c": passed_on(a)}),
    "HONEST software, both arms the same": (False, lambda r, P: software(r, P, 3)),
    "HONEST software, second arm later": (False, lambda r, P: software(r, P, 15)),
    "HONEST software, second arm later, no commands logged": (False, lambda r, P: software(r, P, 15, first=False, second=False)),
    "HONEST software, second arm slower": (False, lambda r, P: software(r, P, 3, 0.92)),
    "HONEST software, second arm mirrored and later": (False, lambda r, P: software(r, P, 15, mirror=(-1, 1, 1, -1, 1, -1))),
    "HONEST software, coarse sensors, rounded commands": (False, rounded),
    "HONEST software moves one arm, the other copies its readings": (False, copied_back),
    "HONEST robot first, a motorised second arm copies it": (False, motorised),
    "HONEST two arms doing different things": (False, lambda r, P: {"a": arm(P, r, 3, 0.8), "b": arm(path(r, len(P)), r, 3, 0.8), "c": clean(P)}),
}


def tell(name):
    truth, make = STORIES[name]
    n = 20000 if make is late_takeover else 3000
    hits, wrong_time = 0, 0
    for s in range(SEEDS):
        r = random.Random(s)
        found = held_arms(make(r, path(r, 3000)), 0, n * 10 * MS)
        hits += any(h["arm"] == "a" for h in found)
        if make is late_takeover and found:
            wrong_time += sum(k < 179 for k in found[0]["seconds"])
    return name, truth, hits, wrong_time


def ros1(p):
    u, d = lambda n: struct.pack("<I", n), lambda v: struct.pack("<I", len(v)) + struct.pack(f"<{len(v)}d", *v)
    t = lambda s: u(len(s)) + s.encode()
    head = struct.pack("<3I", 7, 1, 2) + t("base")
    names = u(3) + t("j1") + t("joint_two") + t("x")
    return {
        "JointState": head + names + d(p) + d([1.0, 2.0, 3.0]) + d([4.0, 5.0, 6.0]),
        "JointTrajectory": head + names + u(1) + d(p) + d([]) + d([]) + d([]) + struct.pack("<2i", 0, 5),
        "Float64MultiArray": u(1) + t("joints") + struct.pack("<2I", 3, 3) + u(0) + d(p),
    }


def log(path, topics):
    from mcap.writer import Writer

    with open(path, "wb") as f:
        w = Writer(f)
        w.start()
        rows = []
        for topic, R in topics.items():
            kind = "sensor_msgs/msg/JointState" if R[0][3] else "std_msgs/msg/Float64MultiArray"
            c = w.register_channel(topic=topic, message_encoding="json", schema_id=w.register_schema(name=kind, encoding="jsonschema", data=b"{}"))
            rows += [(r[0], c, {"name": [], "position": r[1], "velocity": r[2], "effort": r[3]} if R[0][3] else {"data": r[1]}) for r in R]
        for i, (t, c, body) in enumerate(sorted(rows, key=lambda x: x[0])):
            w.add_message(channel_id=c, log_time=t, publish_time=t, sequence=i, data=json.dumps(body).encode())
        w.finish()


if __name__ == "__main__":
    bad = 0

    def say(ok, text):
        global bad
        bad += not ok
        print(("ok: " if ok else "FAIL: ") + text)

    with ProcessPoolExecutor(6) as ex:
        for name, truth, hits, wrong_time in ex.map(tell, STORIES):
            say(hits == SEEDS * truth and not wrong_time, f"{name}: somebody held it in {hits}/{SEEDS}" + (f", {wrong_time} s too early" if wrong_time else ""))
    for kind, data in ros1([0.1, -0.2, 0.3]).items():
        say(arm_row(ros1_command("x/" + kind, data))[0] == (0.1, -0.2, 0.3), f"ROS 1 {kind} is read")
    from quaill.engine import run
    from quaill.report import drove_json, render_drove

    with tempfile.TemporaryDirectory() as tmp:
        r = random.Random(1)
        P = path(r, 2500)
        for name, topics, want in (("held", person(r, P), "PROBABLY DRIVING"), ("not", software(r, P, 15), "CAN'T TELL")):
            f = str(pathlib.Path(tmp) / f"{name}.mcap")
            log(f, topics)
            rep = run(f, "none", "")
            say(want in render_drove(rep), f"a log file, arm {name} by somebody: {want}")
            say(bool(drove_json(rep)["person_driving"]) == (name == "held"), f"  the same in the machine-readable answer")
    print("known miss: software that moves the first arm with unrecorded commands looks like a person if that arm measures force behind its gears")
    print("known miss: a person whose arm's readings reach the robot by a way that isn't in the log can't be told from software")
    print("ok: leadarm" if not bad else f"{bad} FAILED")
    raise SystemExit(bool(bad))
