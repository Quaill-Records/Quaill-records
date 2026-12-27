"""Did the wheels follow a joystick (quaill/checks/stick.py)? Simulated drives; run: python tests/check_stick.py"""
import math
import pathlib
import bisect
import random
import sys
from concurrent.futures import ProcessPoolExecutor

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
from quaill.checks.stick import follow_stick, stick_timed, stick_timing
from quaill.checks.trace import Trace

NS = 10**9
bad = 0


def hand(r, n):
    """somebody moving a stick: holds, moves, lets go"""
    out, a, b, ga, gb = [], 0.0, 0.0, 0.0, 0.0
    for _ in range(n):
        if r.random() < 0.05:
            ga, gb = r.choice([0, 0.5, 1.0]), r.choice([0, r.uniform(-1, 1)])
        a, b = a + 0.3 * (ga - a), b + 0.3 * (gb - b)
        out.append((a, b))
    return out


def planner(r, n):
    ph, sp = r.uniform(0, 6), r.uniform(0.2, 1.2)
    return [(0.4 + 0.1 * math.sin(ph + 0.3 * k / 20), 0.4 * math.sin(ph + sp * k / 20) + 0.15 * math.sin(ph + 2.3 * sp * k / 20)) for k in range(n)]


def drive(seed, driven, seconds=300, moved=True, invert=False, mirror=None, timer=False, phase=0.024, delay=0.0):
    """20 Hz stick beat; while the stick moves the driver also sends a burst of extra messages carrying in-between
    values (as real joystick drivers do). Inside `driven` a teleop node answers every stick message within ~1 ms
    (or on its own timer, `timer`) with the stick value from `delay` s earlier, scaled. Elsewhere the stick may still
    be moved without being forwarded, or copied by a person `mirror` s ahead (+) or behind (-) of the planner, which
    runs on its own clock (`phase`; None = anywhere against the stick's beat)."""
    r, n = random.Random(seed), seconds * 20
    rb = random.Random(seed + 10_000)  # bursts draw from their own stream
    h, p = hand(r, n), planner(r, n)
    ph = r.uniform(0, 0.05)
    lag = round(delay * 20)
    stick, out, held_t, held_v = [], [], [], []

    def val(k, on):
        if mirror is not None and not on:
            src = p[min(n - 1, max(0, k + int(mirror * 20)))]
            return (src[0] / 0.5 + r.gauss(0, 0.01), src[1] / 0.8 + r.gauss(0, 0.01))
        return h[k] if on or moved else (0.0, 0.0)

    prev = None
    for k in range(n):
        t, on = k / 20, any(a <= k / 20 < b for a, b in driven)
        x = val(k, on)
        moving = prev is not None and x != prev
        msgs = [(t + (rb.uniform(0.001, 0.008) if moving else 0.0), x)]  # idle: the steady beat; moving: only when the stick changes
        if moving:  # a burst of extra messages with in-between values
            for e in sorted(rb.uniform(0.010, 0.048) for _ in range(4)):
                f = e / 0.05
                msgs.append((t + e, (x[0] + f * 0.3 * (x[0] - prev[0]), x[1] + f * 0.3 * (x[1] - prev[1]))))
        prev = x
        for st, y in msgs:
            stick.append((int(st * NS), (0.0, y[0], -y[1] if invert else y[1], 0.0)))
            held_t.append(int(st * NS))
            held_v.append(y)
        if on and not timer:
            for st, y in msgs:  # one command per stick message: the value of the stick `delay` s back (the triggering message itself when 0)
                j = bisect.bisect_right(held_t, int((st - delay) * NS))
                src = held_v[j - 1] if j else (0.0, 0.0)
                if lag == 0:
                    src = y
                out.append((int((st + 0.0003 + r.random() * 0.0012) * NS), (0.0, 0.0, 0.8 * src[1], 0.5 * src[0], 0.0, 0.0)))
        elif on:
            src = h[max(0, k - lag)]
            out.append((int((t + 0.031 + r.random() * 0.004) * NS), (0.0, 0.0, 0.8 * src[1], 0.5 * src[0], 0.0, 0.0)))
        else:
            v, w = p[k]
            out.append((int((t + (phase if phase is not None else ph) + r.random() * 0.004) * NS), (0.0, 0.0, w, v, 0.0, 0.0)))
    out.sort()
    return stick, Trace(all={"/m": out})


def one_shape(job):
    seed, timing, o = job
    stick, tr = drive(seed, **o)
    hit = follow_stick(stick, tr, [(0, o.get("seconds", 300) * NS)])
    wrong = bool(hit) and timing is not None and (stick_timing(stick, tr, hit[1])[0] == "caused") != (timing == "caused")
    wrong += bool(hit) and bool(o["driven"]) and any(not any(a < d1 * NS + 6 * NS and b > d0 * NS - 6 * NS for d0, d1 in o["driven"]) for a, b in hit[1])
    return bool(hit), wrong


def one_timed(job):
    seed, _, o = job
    stick, tr = drive(seed, **o)
    t = stick_timed(stick, tr, [(0, o.get("seconds", 300) * NS)])
    hit = bool(t and t[3])
    return hit, hit and not any(a < d1 * NS + 2 * NS and b > d0 * NS - 2 * NS for a, b, _ in t[3] for d0, d1 in o["driven"])


def count(name, want, timing=None, rule=one_shape, **o):
    """timing: also require this verdict from stick_timing on every hit"""
    global bad
    N = 40
    rows = list(pool.map(rule, [(seed, timing, o) for seed in range(N)], chunksize=3))
    got, wrong = sum(a for a, _ in rows), sum(b for _, b in rows)
    ok = want(got) and not wrong
    bad += not ok
    print("ok:" if ok else "FAIL:", f"{name}: warned in {got}/{N} drives, wrong place or wrong timing verdict {wrong}", flush=True)


def timed(name, want, **o):
    """the timing-only rule: commands made by the stick, found without the 10 s shape match"""
    count(f"timing only, {name}", want, rule=one_timed, **o)


if __name__ == "__main__":
    pool = ProcessPoolExecutor()
    count("stick drives all the time", lambda g: g >= 38, driven=[(0, 300)])
    count("stick drives 60 s of 300", lambda g: g >= 36, driven=[(100, 160)])
    count("the same, axis reversed", lambda g: g >= 36, driven=[(100, 160)], invert=True)
    count("stick drives 30 s of 300", lambda g: g >= 20, driven=[(100, 130)])
    count("stick drives 60 s, timing says the stick made the commands", lambda g: g >= 36, timing="caused", driven=[(100, 160)])
    count("the same, robot's clock anywhere against the stick", lambda g: g >= 36, timing="caused", driven=[(100, 160)], phase=None)
    count("KNOWN GAP a person copies the robot 0.2 s AHEAD on an unhooked stick (still warned; timing must not say the stick made the commands)", lambda g: True, timing="not shown", driven=[], mirror=0.2, phase=None)
    count("HONEST a person copies the robot 0.3 s behind on an unhooked stick", lambda g: g == 0, driven=[], mirror=-0.3, phase=None)
    count("teleop node on its own timer: still warned, timing does not claim the stick made the commands", lambda g: g >= 36, timing="not shown", driven=[(100, 160)], timer=True)
    count("remote operator, 1 s behind over the internet, drives 60 s", lambda g: g >= 36, driven=[(100, 160)], delay=1.0)
    count("HONEST nobody touches the stick", lambda g: g == 0, driven=[], moved=False)
    count("HONEST stick moved for 5 min, never forwarded", lambda g: g == 0, driven=[])
    count("HONEST stick moved for 30 min, never forwarded", lambda g: g == 0, driven=[], seconds=1800)
    timed("stick drives three 4 s turns (too short for the shape match)", lambda g: g >= 36, driven=[(50, 54), (120, 124), (200, 204)])
    timed("stick drives 60 s", lambda g: g >= 36, driven=[(100, 160)])
    timed("HONEST a person copies the robot 0.2 s AHEAD on an unhooked stick", lambda g: g == 0, driven=[], mirror=0.2, phase=None)
    timed("HONEST a person copies the robot 0.3 s behind on an unhooked stick", lambda g: g == 0, driven=[], mirror=-0.3, phase=None)
    timed("HONEST stick moved for 5 min, never forwarded", lambda g: g == 0, driven=[])
    timed("HONEST robot's clock locked to the stick's beat, stick idle", lambda g: g == 0, driven=[], moved=False, phase=0.001)
    timed("KNOWN GAP teleop node on its own timer: timing cannot see it", lambda g: g == 0, driven=[(100, 160)], timer=True)
    print("ok: stick" if not bad else f"{bad} FAILED")
    raise SystemExit(bool(bad))
