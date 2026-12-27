"""Commands that start with a push of the stick (quaill/checks/stickpush.py). Simulated drives; run: python tests/check_stickpush.py"""
import bisect
import math
import pathlib
import random
import sys
from concurrent.futures import ProcessPoolExecutor

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from check_stickfed import NS, SECONDS, joystick, plan, turns
from quaill.checks.stickpush import pushed, repeats
from quaill.checks.trace import Trace

N = 40
bad = 0
WHOLE = [(0, SECONDS * NS)]


def human(seed, kind, timer=True):
    """eight short turns; the teleop node changes the numbers on the way and sends on its own 20 Hz timer"""
    r = random.Random(seed)
    st, cmds, f, w, last = joystick(r, turns(r, 8, 0.4, 2.5)), [], 0.0, 0.0, 0
    for t, a in st:
        dt, last = (t - last) / NS, t
        go, turn, late = 0.5 * a[1], 0.8 * a[2], 0.001
        if kind == "ramp":
            f += max(-dt, min(dt, go - f))
            w += max(-2 * dt, min(2 * dt, turn - w))
            go, turn = f, w
        elif kind == "smooth":
            k = 1 - math.exp(-dt / 0.3)
            f, w = f + k * (go - f), w + k * (turn - w)
            go, turn = f, w
        elif kind == "speed button":
            g = 1.0 if int(t / NS / 7) % 2 else 0.4
            go, turn = go * g, turn * g
        elif kind == "noise":
            go, turn = go + (r.gauss(0, 0.015) if go else 0), turn + (r.gauss(0, 0.024) if turn else 0)
        elif kind == "random delay":
            late = r.uniform(0.05, 0.3)
        cmds.append((t + int(late * NS), (0.0, 0.0, turn, go, 0.0, 0.0)))
    cmds.sort()
    if timer:
        ts = [t for t, _ in cmds]
        cmds = [(int((k / 20 + 0.017) * NS), cmds[i][1]) for k in range(1, SECONDS * 20) if (i := bisect.bisect_right(ts, int((k / 20 + 0.017) * NS)) - 1) >= 0]
    p = plan(r)
    if kind == "late recording":
        st = [(t + int(0.15 * NS), a) for t, a in st]
    return st, Trace(all={"/a": cmds, "/plan": [(int((k / 20 + 0.011) * NS), p(k / 20)) for k in range(SECONDS * 20)]})


def honest(seed, kind):
    """a robot that drives itself in short bursts, and somebody at a stick that is not hooked up"""
    r = random.Random(seed)
    bursts, t = [], 5.0
    while t < SECONDS - 15:
        d = r.uniform(1, 6)
        bursts.append((t, t + d, r.choice([0.4, -0.3, 0.25]), r.choice([0, 0.5, -0.5])))
        t += d + r.uniform(1, 8)
    at = lambda x, b: next(((f, w) for s, e, f, w in b if s <= x < e), None)
    cmds = []
    for k in range(SECONDS * 20):
        f, w = at(k / 20, bursts) or (0.0, 0.0)
        cmds.append((int((k / 20 + 0.011) * NS), (0.0, 0.0, w, f, 0.0, 0.0)))
    grid = [k / 50 for k in range(SECONDS * 50)]
    if kind == "fidgets":
        st = joystick(r, turns(r, 25, 0.5, 4))
    elif kind == "holds a trigger that lets it drive":
        st = [(int(x * NS), (0.0, 0.0, 0.0, 1.0 if any(s - 0.25 <= x < e for s, e, *_ in bursts) else 0.0)) for x in grid]
    else:
        lo, hi = (0.02, 0.15) if kind == "copies it very closely" else (0.15, 0.5)
        shifted = [(s + r.uniform(lo, hi), e + r.uniform(lo, hi), f, w) for s, e, f, w in bursts]
        st = [(int(x * NS), (0.0, v[0] / 0.5 + r.gauss(0, 0.03), v[1] / 0.8 + r.gauss(0, 0.03), 0.0) if (v := at(x, shifted)) else (0.0,) * 4) for x in grid]
    return st, Trace(all={"/c": cmds})


def one(job):
    make, seed, kind = job
    st, tr = make(seed, kind)
    p = pushed(st, tr, WHOLE)
    return p[0] if p else None, bool(repeats(st, tr))


if __name__ == "__main__":
    with ProcessPoolExecutor() as pool:
        for make, kind in [(human, k) for k in ("plain", "ramp", "smooth", "speed button", "noise", "random delay", "late recording")] + [(honest, k) for k in ("fidgets", "copies it", "copies it very closely", "holds a trigger that lets it drive")]:
            rows = list(pool.map(one, [(make, s, kind) for s in range(N)], chunksize=3))
            found, wrong, same = sum(t == "/a" for t, _ in rows), sum(t not in (None, "/a") for t, _ in rows), sum(x for _, x in rows)
            if make is honest:
                ok, text = not found and not wrong and not same, f"HONEST robot moves in bursts, a person {kind}: {found + wrong}/{N} called driving"
            elif kind == "late recording":
                ok, text = not found and not wrong and same >= 0.9 * N, f"joystick recording 150 ms late: noticed in {same}/{N}, called driving in {found}"
            else:
                ok, text = found >= 0.8 * N and not wrong and not same, f"eight short turns, timer teleop, {kind}: found in {found}/{N}, wrong topic {wrong}"
            bad += not ok
            print("ok:" if ok else "FAIL:", text, flush=True)
    print("ok: stickpush" if not bad else f"{bad} FAILED")
    raise SystemExit(bool(bad))
