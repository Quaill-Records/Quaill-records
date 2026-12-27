"""Which topic does the joystick feed (quaill/checks/stickfed.py)? Simulated drives; run: python tests/check_stickfed.py"""
import bisect
import math
import pathlib
import random
import sys
from concurrent.futures import ProcessPoolExecutor

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
from quaill.checks.stickfed import fed
from quaill.checks.trace import Trace

NS = 10**9
SECONDS = 300
N = 60
bad = 0


def plan(r):
    a, b, c = r.uniform(0, 6), r.uniform(0.2, 1.2), r.uniform(0, 6)
    return lambda t: (0.0, 0.0, 0.4 * math.sin(a + b * t) + 0.15 * math.sin(c + 2.3 * b * t), 0.4 + 0.1 * math.sin(c + 0.3 * t), 0.0, 0.0)


def joystick(r, turns):
    """a driver as joystick drivers behave: messages every 8-20 ms while the stick moves, a 50 ms beat while it does not"""
    out, t, x, goal = [], 0.0, [0.0, 0.0], [0.0, 0.0]
    while t < SECONDS:
        if any(a <= t < b for a, b in turns):
            if r.random() < 0.04 or goal == [0.0, 0.0]:
                goal = [r.uniform(-1, 1), r.uniform(-1, 1)]
        else:
            goal = [0.0, 0.0]
        moving = any(abs(g - v) > 0.01 for g, v in zip(goal, x))
        x = [v + max(-0.06, min(0.06, g - v)) for g, v in zip(goal, x)] if moving else list(goal)
        out.append((int(t * NS), (0.0, round(x[0], 3), round(x[1], 3), 0.0)))
        t += r.uniform(0.008, 0.02) if moving else 0.05
    return out


def turns(r, n, lo, hi):
    return [(a, a + r.uniform(lo, hi)) for a in sorted(r.uniform(5, SECONDS - 10) for _ in range(n))]


def human(seed, n=6, lo=0.4, hi=2.0, timer=None, delay=(0.0003, 0.0015), curve=1.0):
    r = random.Random(seed)
    tt = turns(r, n, lo, hi)
    st = joystick(r, tt)
    f = lambda v: math.copysign(abs(v) ** curve, v)
    val = lambda a: (0.0, 0.0, 0.8 * f(a[2]), 0.5 * f(a[1]), 0.0, 0.0)
    if timer:
        ts, cmds, t = [t for t, _ in st], [], 0.017
        while t < SECONDS:
            cmds.append((int(t * NS), val(st[bisect.bisect_right(ts, int(t * NS)) - 1][1])))
            t += timer
    else:
        cmds = sorted((t + int(r.uniform(*delay) * NS), val(a)) for t, a in st)
    p = plan(r)
    return st, Trace(all={"/a": cmds, "/plan": [(int((k / 20 + 0.011) * NS), p(k / 20)) for k in range(SECONDS * 20)]}), tt


def honest(seed, kind):
    r = random.Random(seed)
    p = plan(r)
    grid = [k / 20 for k in range(SECONDS * 20)]
    cmds = [(int((t + 0.011 + r.uniform(0, 0.002)) * NS), p(t)) for t in grid]
    if kind == "unplugged":
        st = joystick(r, turns(r, 20, 2, 10))
    elif kind == "copies":  # a person mirrors the robot 0.2 s behind
        st = [(int(t * NS), (0.0, p(t - 0.2)[3] / 0.5 + r.gauss(0, 0.01), p(t - 0.2)[2] / 0.8 + r.gauss(0, 0.01), 0.0)) for t in grid]
    elif kind == "echo":  # software shows the robot's own command as a joystick
        st = [(int((t + 0.031) * NS), (0.0, p(t)[3] / 0.5, p(t)[2] / 0.8, 0.0)) for t in grid]
    else:  # "trigger": the robot drives itself while a person holds an analog trigger
        tt = turns(r, 12, 3, 20)
        st = joystick(r, tt)
        st = [(t, (0.0, 0.0, 0.0, min(1.0, 4 * max(abs(a[1]), abs(a[2]))))) for t, a in st]
        cmds = [(t + int(r.uniform(0.0003, 0.0015) * NS), p(t / NS) if a[3] > 0.5 else (0.0,) * 6) for t, a in st]
    return sorted(st), Trace(all={"/c": sorted(cmds)}), []


def joined(seed, hooked=True):
    """80 minutes: 16 drives in a row. The speed setting changes half way; the last 25 minutes hold one short tap."""
    st, cmds, plans, tt = [], [], [], []
    for k in range(16):
        s, tr, t = human(seed * 100 + k, n=6 if k < 11 else 1 if k == 14 else 0, lo=0.5)
        d = k * SECONDS * NS
        gain = 1.0 if k < 6 else 0.5
        st += [(x + d, a) for x, a in s]
        cmds += [(x + d, tuple(gain * v for v in c)) for x, c in tr.all["/a"]]
        plans += [(x + d, c) for x, c in tr.all["/plan"]]
        tt += [(a + k * SECONDS, b + k * SECONDS) for a, b in t]
    tr = Trace(all={"/a": cmds, "/plan": plans} if hooked else {"/plan": plans})
    return st, tr, tt


def long_log(seed):
    st, tr, tt = joined(seed)
    v = fed(st, tr, [(0, 16 * SECONDS * NS)])
    near = lambda x, d: x[0] < d[1] * NS + NS and x[1] > d[0] * NS - NS
    st2, tr2, _ = joined(seed, hooked=False)
    return bool(v) and v[0] == "/a", sum(any(near(x, d) for x in v[3]) for d in tt) if v else 0, len(tt), bool(v) and any(near(x, tt[-1]) for x in v[3]), sum(not any(near(x, d) for d in tt) for x in v[3]) if v else 0, bool(fed(st2, tr2, [(0, 16 * SECONDS * NS)]))


def one(job):
    make, seed, o = job
    st, tr, tt = make(seed, **o)
    v = fed(st, tr, [(0, SECONDS * NS)])
    return bool(v), bool(v) and bool(tt) and (v[0] != "/a" or any(not any(a < d1 * NS + NS and b > d0 * NS - NS for d0, d1 in tt) for a, b, _ in v[3]))


def count(name, want, make, **o):
    global bad
    rows = list(pool.map(one, [(make, seed, o) for seed in range(N)], chunksize=4))
    got, wrong = sum(a for a, _ in rows), sum(b for _, b in rows)
    ok = want(got) and not wrong
    bad += not ok
    print("ok:" if ok else "FAIL:", f"{name}: found in {got}/{N} drives, wrong topic or place {wrong}", flush=True)


if __name__ == "__main__":
    pool = ProcessPoolExecutor()
    count("six taps of 0.4-2 s", lambda g: g >= 0.8 * N, human)
    count("the same, teleop node on its own 20 Hz timer", lambda g: g >= 0.8 * N, human, timer=0.05)
    count("the same, answering 9-11 ms late", lambda g: g >= 0.8 * N, human, delay=(0.009, 0.011))
    count("KNOWN GAP 0.5 s away over a network (the shape match in stick.py covers 10 s and more of it)", lambda g: True, human, delay=(0.498, 0.502))
    count("KNOWN GAP answering 5-15 ms late, at random, a stick that sends every 8-20 ms", lambda g: True, human, delay=(0.005, 0.015))
    count("the same, curved stick response", lambda g: g >= 0.8 * N, human, curve=2.0)
    count("one minute of driving", lambda g: g == N, human, n=1, lo=60, hi=60)
    count("KNOWN GAP a single short tap", lambda g: True, human, n=1)
    for kind, words in (("unplugged", "stick moved but not hooked up"), ("copies", "a person copies the robot 0.2 s behind on an unhooked stick"),
                        ("echo", "software shows the robot's own command as a joystick"), ("trigger", "a person holds a trigger that lets the robot drive itself")):
        count(f"HONEST {words}", lambda g: g == 0, honest, kind=kind)
    rows = list(pool.map(long_log, range(12)))
    n, found, lone, wrong, honest_hits = sum(x[2] for x in rows), sum(x[1] for x in rows), sum(x[3] for x in rows), sum(x[4] for x in rows), sum(x[5] for x in rows)
    ok = all(x[0] for x in rows) and found >= 0.8 * n and lone >= 9 and not wrong and not honest_hits
    bad += not ok
    print("ok:" if ok else "FAIL:", f"80 minute logs, speed setting changed half way: {found}/{n} taps placed, the lone tap near the end in {lone}/12, wrong place {wrong}; same logs, stick not hooked up: {honest_hits}/12")
    print("ok: stickfed" if not bad else f"{bad} FAILED")
    raise SystemExit(bool(bad))
