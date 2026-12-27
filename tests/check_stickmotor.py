"""Robots with no drive command, only numbers per motor (quaill/checks/stickmotor.py). Simulated; run: python tests/check_stickmotor.py"""
import math
import random
import struct
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mcap.writer import Writer  # noqa: E402

from quaill.engine import run  # noqa: E402
from quaill.inputs import TYPE_DEFS  # noqa: E402
from quaill.plain import facts  # noqa: E402
from quaill.report import render_drove  # noqa: E402

NS = 1_000_000_000
T0 = 1_700_000_000 * NS


def joy(axes) -> bytes:
    b = b"\0\1\0\0" + struct.pack("<iI", 0, 0) + struct.pack("<I", 1) + b"\0" + b"\0" * 3
    return b + struct.pack("<I", len(axes)) + struct.pack(f"<{len(axes)}f", *axes) + struct.pack("<I", 0)


def motor(v) -> bytes:
    return b"\0\1\0\0" + struct.pack("<bxxxxxxxd", 0, v)


def log(folder, name, who, wheel, extra=None, seconds=100, seed=1):
    """who(t) -> does a person hold the stick; wheel(k, a, b, t, person) -> number for wheel k"""
    r = random.Random(seed)
    path = Path(folder) / f"{name}.mcap"
    with path.open("wb") as f:
        w = Writer(f)
        w.start("ros2", "test")
        js = w.register_schema("sensor_msgs/msg/Joy", "ros2msg", TYPE_DEFS["sensor_msgs/msg/Joy"].encode())
        ms = w.register_schema("team_msgs/msg/Motor", "ros2msg", b"int8 mode\nfloat64 value\n")
        cj = w.register_channel("/pad", "cdr", js)
        cm = [w.register_channel(t, "cdr", ms) for t in ("/left/ctrl", "/right/ctrl", "/thing")]
        a = b = ta = tb = 0.0
        for i in range(seconds * 50):
            t = i / 50
            ns = T0 + int(t * NS) + r.randint(0, 2_000_000)
            if i % 35 == 0:
                ta, tb = r.uniform(-1, 1), r.uniform(-1, 1)
            p = who(t)
            a, b = (a + (ta - a) * 0.15, b + (tb - b) * 0.15) if p else (0.0, 0.0)
            x, y = round(a * 127) / 127, round(b * 127) / 127
            w.add_message(cj, ns, joy([y, x, 0.0, 0.0]), ns)
            for k in (0, 1):
                w.add_message(cm[k], ns + 1_500_000, motor(wheel(k, x, y, t, p)), ns + 1_500_000)
            if extra:
                w.add_message(cm[2], ns + 1_600_000, motor(extra(x, y, t, r)), ns + 1_600_000)
        w.finish()
    return str(path)


mix = lambda k, x, y: 0.5 * (x - y) if k == 0 else 0.5 * (x + y)
plan = lambda k, t: 0.3 + (0.05 if k else -0.05) * math.sin(0.7 * t)
state = {}


def smooth(k, x, y, t, p):
    if t == 0:
        state[k] = 0.0
    state[k] = state.get(k, 0.0) * 0.9 + 0.1 * mix(k, x, y)
    return state[k]


def main() -> int:
    bad = []

    def check(name, ok, got=""):
        print(("ok    " if ok else "WRONG ") + name + ("" if ok else f"   {got}"))
        if not ok:
            bad.append(name)

    with tempfile.TemporaryDirectory() as d:
        def ask(name, *a, **k):
            rep = run(log(d, name, *a, **k), "none", "")
            return rep, facts(rep), render_drove(rep)

        first = lambda t: t < 50
        rep, f, text = ask("tank", first, lambda k, x, y, t, p: mix(k, x, y) if p else plan(k, t))
        secs = sum(b - a for a, b in f["person"]) / NS
        check("two stick axes mixed per track, then software: the person's half is found", 45 < secs < 51, (secs, f["head"]))
        check("and it says so", "PROBABLY DRIVING" in text, text)

        rep, f, text = ask("software", lambda t: False, lambda k, x, y, t, p: plan(k, t))
        check("software alone, stick at rest: nobody accused, and no answer claimed", not f["person"] and "CAN'T TELL" in text and "can't show" in f["head"], text)

        rep, f, text = ask("touched", first, lambda k, x, y, t, p: plan(k, t))
        check("stick moved, motors do something else: can't tell, and when", not f["person"] and "changed for" in text, text)

        rep, f, text = ask("smooth", first, smooth)
        check("smoothed stick: can't tell instead of no sign", "NO SIGN" not in text and "No sign" not in f["head"], text)

        rep, f, text = ask("copy", first, lambda k, x, y, t, p: plan(k, t), extra=lambda x, y, t, r: x)
        check("a second copy of the stick is not driving", not f["person"] and any(z.code == "STICK_COPIED" for z in rep.control.findings), text)

        rep, f, text = ask("one", first, lambda k, x, y, t, p: (x if k == 0 else y) if p else plan(k, t))
        check("one axis per track as it is, and software used the same topics: found", f["person"], text)

        rep, f, text = ask("encoder", first, lambda k, x, y, t, p: plan(k, t), extra=lambda x, y, t, r: 0.4 * x + r.gauss(0, 0.03))
        check("a noisy measurement that follows the stick is not a command", not f["person"], text)

        hits = 0
        for s in range(12):  # a person's stick and a robot that moves alike by chance
            q = random.Random(100 + s)
            u = [q.uniform(0.2, 1.5) for _ in range(4)]
            rep, f, text = ask(f"chance{s}", lambda t: True, lambda k, x, y, t, p: math.sin(u[k] * t) * math.sin(u[k + 2] * t), seconds=40, seed=s)
            hits += bool(f["person"])
        check("12 robots that ignore the stick: nobody accused", hits == 0, hits)
    print("all good" if not bad else f"{len(bad)} wrong")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
