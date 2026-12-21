"""Did the wheels follow a joystick (quaill/checks/stick.py)? Simulated drives; run: python tests/check_stick.py"""
import math
import pathlib
import random
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
from quaill.checks.stick import follow_stick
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


def drive(seed, driven, seconds=300, moved=True, invert=False):
    """20 Hz; the stick drives inside `driven`, elsewhere it may still be moved without being forwarded"""
    r, n = random.Random(seed), seconds * 20
    h, p = hand(r, n), planner(r, n)
    stick, out = [], []
    for k in range(n):
        t, on = k / 20, any(a <= k / 20 < b for a, b in driven)
        x = h[k] if on or moved else (0.0, 0.0)
        stick.append((int(t * NS), (0.0, x[0], -x[1] if invert else x[1], 0.0)))
        src = h[max(0, k - 3)]
        v, w = (0.5 * src[0], 0.8 * src[1]) if on else p[k]
        out.append((int((t + r.random() * 0.01) * NS), (0.0, 0.0, w, v, 0.0, 0.0)))
    return stick, Trace(all={"/m": out})


def count(name, want, **o):
    global bad
    got = wrong = 0
    N = 40
    for seed in range(N):
        stick, tr = drive(seed, **o)
        hit = follow_stick(stick, tr, [(0, o.get("seconds", 300) * NS)])
        got += bool(hit)
        wrong += bool(hit) and any(not any(a < d1 * NS + 6 * NS and b > d0 * NS - 6 * NS for d0, d1 in o["driven"]) for a, b in hit[1])
    ok = want(got) and not wrong
    bad += not ok
    print("ok:" if ok else "FAIL:", f"{name}: noticed in {got}/{N} drives, wrong place {wrong}")


count("stick drives all the time", lambda g: g >= 38, driven=[(0, 300)])
count("stick drives 60 s of 300", lambda g: g >= 36, driven=[(100, 160)])
count("the same, axis reversed", lambda g: g >= 36, driven=[(100, 160)], invert=True)
count("stick drives 30 s of 300", lambda g: g >= 20, driven=[(100, 130)])
count("HONEST nobody touches the stick", lambda g: g == 0, driven=[], moved=False)
count("HONEST stick moved for 5 min, never forwarded", lambda g: g == 0, driven=[])
count("HONEST stick moved for 30 min, never forwarded", lambda g: g == 0, driven=[], seconds=1800)
print("ok: stick" if not bad else f"{bad} FAILED")
raise SystemExit(bool(bad))
