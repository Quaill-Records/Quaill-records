"""Following commands that were reshaped on the way to the motors (quaill/checks/trace.py), over many random drives.
Counts how often a hidden human is noticed and how often an honest robot is suspected. Run: python tests/check_trace.py
"""
import math
import pathlib
import random
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
from quaill.checks.trace import find_shape, learn_shape

NS = 1_000_000_000
HUMAN, HIDDEN, END = (60, 120), (180, 195), 300


def hand(rng, n):
    """a person on a stick: moves to a new position every second or so, never perfectly still"""
    out, v, w, gv, gw = [], 0.0, 0.0, 0.0, 0.0
    for k in range(n):
        if rng.random() < 0.08:
            gv, gw = rng.choice([0, 0.2, 0.4, 0.5]), rng.uniform(-0.8, 0.8)
        v, w = v + 0.4 * (gv - v), w + 0.4 * (gw - w)
        out.append((v, w + rng.gauss(0, 0.01)))
    return out


def planner(rng, n):
    """autonomy: steady speed, slow curves, stops"""
    ph, sp = rng.uniform(0, 6), rng.uniform(0.05, 0.15)
    return [(0.0 if (k // 10) % 47 < 4 else 0.45, 0.35 * math.sin(ph + sp * k / 10) + 0.15 * math.sin(ph + 0.9 * k / 10)) for k in range(n)]


def smoother(x):
    v = w = 0.0
    for a, b in x:
        v, w = v + 0.25 * (a - v), w + 0.25 * (b - w)
        yield v, w


def limiter(x):  # acceleration limits, like a velocity smoother node
    v = w = 0.0
    for a, b in x:
        v, w = v + max(-0.05, min(0.05, a - v)), w + max(-0.12, min(0.12, b - w))
        yield v, w


def scaler(x):
    for a, b in x:
        yield 0.6 * a, 0.8 * b


def msgs(vals, seconds=None):
    return [(int(k * NS / 10), (0.0, 0.0, w, v, 0.0, 0.0)) for k, (v, w) in enumerate(vals) if seconds is None or any(a <= k / 10 < b for a, b in seconds)]


def drive(seed, shape, hidden, idle_stick=False):
    rng = random.Random(seed)
    n = END * 10
    h, p = hand(rng, n), planner(rng, n)
    who = [HUMAN] + ([HIDDEN] if hidden else [])
    chosen = [h[k] if any(a <= k / 10 < b for a, b in who) else p[k] for k in range(n)]
    out = msgs(list(shape(chosen)))
    stick = msgs(h, None if idle_stick else who)
    spans = [(0, HUMAN[0] * NS), (HUMAN[1] * NS, END * NS)]
    s = learn_shape(stick, out, [(HUMAN[0] * NS, HUMAN[1] * NS)])
    found = [iv for a, b in spans for iv in find_shape(s, stick, out, a, b)] if s else []
    return s, found


bad, N = 0, 40
for shape in (smoother, limiter, scaler):
    learned = noticed = wrong = accused = 0
    for seed in range(N):
        s, f = drive(seed, shape, True)
        learned += s is not None
        noticed += any(a < HIDDEN[1] * NS and b > HIDDEN[0] * NS for a, b in f)
        wrong += any(b < HIDDEN[0] * NS or a > HIDDEN[1] * NS for a, b in f)
        _, f = drive(1000 + seed, shape, False, idle_stick=True)  # the stick moves all day long and is never forwarded
        accused += bool(f)
    ok = noticed >= 0.8 * N and wrong + accused <= 0.05 * N
    bad += not ok
    print("ok:" if ok else "FAIL:", f"{shape.__name__:9s} hidden human noticed {noticed}/{N} (input learned in {learned}), wrong place {wrong}/{N}, honest robot suspected {accused}/{N}")
print("ok: trace" if not bad else f"{bad} FAILED")
raise SystemExit(bool(bad))
