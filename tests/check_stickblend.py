"""A person's commands added to a planner's (quaill/checks/stickblend.py). Simulated; run: python tests/check_stickblend.py"""
import bisect
import pathlib
import random
import sys
from concurrent.futures import ProcessPoolExecutor

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from check_stickfed import NS, SECONDS, joystick, plan, turns
from quaill.checks.stickblend import blended
from quaill.checks.trace import Trace

N = 40
bad = 0


def one(job):
    kind, seed = job
    r = random.Random(seed)
    st, p = joystick(r, turns(r, 6, 0.5, 6)), plan(r)
    pl = [(int((k / 20 + 0.011) * NS), p(k / 20)) for k in range(SECONDS * 20)]
    pt, jt, share = [t for t, _ in pl], [t for t, _ in st], r.uniform(0.3, 0.8)
    out = []
    for k in range(1, SECONDS * 20):  # the mixer: its own 20 Hz timer, the last message of each input
        t = int((k / 20 + 0.031) * NS)
        i, j = bisect.bisect_right(pt, t) - 1, bisect.bisect_right(jt, t) - 1
        if i < 0 or j < 0:
            continue
        a, v = st[j][1], pl[i][1]
        add = (0.0, 0.0) if kind != "person adds" else ((1 - share) * 0.8 * a[2], (1 - share) * 0.5 * a[1])
        slow = share if kind != "robot at its own varying speed" else share * (0.5 + 0.5 * ((k // 97) % 2))
        out.append((t, (0.0, 0.0, slow * v[2] + add[0], slow * v[3] + add[1], 0.0, 0.0)))
    hit = blended(st, Trace(all={"/mix": out, "/plan": pl}), [(0, SECONDS * NS)])
    return hit[0] if hit else None


if __name__ == "__main__":
    with ProcessPoolExecutor() as pool:
        for kind, want in (("person adds", 0.85), ("robot slowed down by a fixed share", 0), ("robot at its own varying speed", 0)):
            hits = list(pool.map(one, [(kind, s) for s in range(N)], chunksize=3))
            n = sum(h == "/mix" for h in hits)
            ok = n >= want * N and sum(h is not None for h in hits) == n if want else not any(hits)
            bad += not ok
            print("ok:" if ok else "FAIL:", f"{'' if want else 'HONEST stick moved but not hooked up, '}{kind}: called shared control in {n}/{N}", flush=True)
    print("ok: stickblend" if not bad else f"{bad} FAILED")
    raise SystemExit(bool(bad))
