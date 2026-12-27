"""Commands on the steps of a stick nobody recorded (quaill/checks/stickgrid.py). Simulated; run: python tests/check_stickgrid.py"""
import math
import pathlib
import random
import sys
from concurrent.futures import ProcessPoolExecutor

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
from quaill.checks.stickgrid import ONE_GRID, grid_stretches
from quaill.checks.trace import trace_vectors

NS = 1_000_000_000
N = 40
HZ = 20
bad = 0


def wish(r, n, top):
    """where somebody wants the speed to go: turns of a few seconds, rest in between"""
    v, out, goal = 0.0, [], 0.0
    for i in range(n):
        if i % int(HZ * r.uniform(1, 4) + 1) == 0:
            goal = r.choice([0, r.uniform(-top, top), r.uniform(0, top), top])
        v += max(-0.05, min(0.05, 0.3 * (goal - v)))
        out.append(v)
    return out


def stick(x, top, levels, dead):
    b = max(-1.0, min(1.0, round(1.1 * x / top * levels) / levels))
    return top * (0.0 if abs(b) <= dead else math.copysign((abs(b) - dead) / (1 - dead), b))


def speeds(kind, r, n, top):
    p = wish(r, n, top)
    if kind == "ordinary gamepad":
        dead = r.uniform(0.05, 0.15)
        return [stick(x, top, 127, dead) for x in p]
    if kind == "fine gamepad":
        dead = r.choice([0.0, r.uniform(0.05, 0.15)])
        return [stick(x, top, 32767, dead) for x in p]
    if kind == "smoothed gamepad":
        v, out = 0.0, []
        for x in p:
            v += 0.2 * (stick(x, top, 127, 0.1) - v)
            out.append(v)
        return out
    if kind == "rounded to 0.01":
        return [round(x, 2) for x in p]
    if kind == "rounded to 0.00001":
        return [round(x, 5) for x in p]
    if kind == "picked from a list of speeds":
        m = r.randint(20, 250)
        return [round(x / top * m) * top / m for x in p]
    if kind == "counted in wheel ticks":
        q = 2 * math.pi * 0.1 / r.choice([1024, 2048, 4096]) * 20
        return [round(x / q) * q for x in p]
    if kind == "acceleration limit":
        a, v, out, goal = top / r.uniform(80, 260), r.uniform(0, 0.01), [], 0.0
        for i in range(n):
            if i % 60 == 0:
                goal = r.choice([0, top, r.uniform(0, top)])
            v += max(-a, min(a, goal - v))
            out.append(v)
        return out
    return p  # any number


def smoothed(line, how, r):
    """what a smoother between the stick and the motors makes of it"""
    out, v, most, share = [], 0.0, max(map(abs, line)) / r.uniform(15, 60), r.uniform(0.15, 0.6)
    for x in line:
        v += max(-most, min(most, x - v)) if how == "limit" else share * (x - v)
        out.append(v)
    return out


def binned(seed, zeros=False):
    """a policy that picks one of 256 speeds from lowest to highest, for each number"""
    r = random.Random(seed)
    out = []
    for i, (x, y) in enumerate(zip(wish(r, HZ * 200, 1.0), wish(r, HZ * 200, 1.0))):
        pick = lambda v, lo, hi: lo + round((min(hi, max(lo, v + r.gauss(0, 0.05))) - lo) / (hi - lo) * 255) / 255 * (hi - lo)
        out.append((int((i / HZ + 0.011) * NS), (0.0, 0.0, pick(y, -0.93, 1.04), pick(x, -0.12 if seed % 2 else -1.0, 0.87 if seed % 2 else 1.0), 0.0, 0.0)))
    return trace_vectors({"/cmd_vel": out})


def one(job):
    kind, seed = job
    r = random.Random(seed)
    top = r.uniform(0.2, 1.5)
    kind, _, how = kind.partition(", then a ")
    a, w = speeds(kind, r, HZ * 300, top), speeds(kind, r, HZ * 300, 1.7 * top)
    if how:
        a, w = smoothed(a, how, r), smoothed(w, how, r)
    src = [(int((i / HZ + 0.011) * NS), (0.0, 0.0, y, x, 0.0, 0.0)) for i, (x, y) in enumerate(zip(a, w))]
    tr = trace_vectors({"/in": src, "/motors": [(t + 400_000, v) for t, v in src], "/idle": [(t + 7_000_000, (0.0,) * 6) for t, _ in src]})
    return any(v[3:] != ONE_GRID for v, _ in grid_stretches(tr, [(0, 300 * NS)]).values())


if __name__ == "__main__":
    cases = [("ordinary gamepad", 0.9), ("fine gamepad", 0.9), ("smoothed gamepad", 0.8), ("ordinary gamepad, then a limit", 0.5), ("ordinary gamepad, then a filter", 0.8)] + [(f"{k}, then a {how}", 0) for k in ("any number", "rounded to 0.01", "picked from a list of speeds", "counted in wheel ticks") for how in ("limit", "filter")] + [(k, 0) for k in ("any number", "rounded to 0.01", "rounded to 0.00001", "picked from a list of speeds", "counted in wheel ticks", "acceleration limit")]
    with ProcessPoolExecutor() as pool:
        hits = list(pool.map(one, [(k, s) for k, _ in cases for s in range(N)], chunksize=5))
    for i, (kind, want) in enumerate(cases):
        n = sum(hits[i * N : (i + 1) * N])
        ok = want is None or (n >= want * N if want else n == 0)
        bad += not ok
        print("ok:" if ok else "FAIL:", f"{'a person, ' if want != 0 else 'HONEST planner, speeds: '}{kind}: said to be a stick in {n}/{N}" + (" (known miss)" if want is None else ""))
    got = [grid_stretches(binned(s), [(0, 300 * NS)]) for s in range(N)]
    clear = [v for g in got for v, _ in g.values() if v[3:] != ONE_GRID]
    bad += bool(clear)
    print("ok:" if not clear else "FAIL:", f"HONEST policy that picks from 256 speeds: called a stick in {len(clear)}/{N}, 'can't tell' in {sum(map(bool, got)) - len(clear)}")
    print("ok: stickgrid" if not bad else f"{bad} FAILED")
    raise SystemExit(bool(bad))
