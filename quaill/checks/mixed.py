"""Which episodes were recorded with another arm or calibration?

A joint sensor counts whole steps. How big a step is in the file depends on the sensor and, where positions are stored in units of their own
range, on how that arm was calibrated. An episode whose steps have another size came from another arm, was calibrated again, or was computed
afterwards. Two arms of the same model that store plain degrees have the same steps: they can't be told apart.
"""
from __future__ import annotations

import math


def step_of(values) -> float | None:
    """size of the steps the values lie on, or None. The values are one joint's readings in one episode."""
    v = sorted(set(values))
    if len(v) < 40: return None
    d = sorted(b - a for a, b in zip(v, v[1:]))
    floor = 4e-7 * max(abs(v[0]), abs(v[-1]))  # what a 32-bit number can't hold
    d = [x for x in d if x > 4 * floor]
    if len(d) < 30: return None
    q = d[len(d) // 10]
    if d[len(d) // 10] > 1.2 * d[0] + 4 * floor and sum(x < .6 * q for x in d) > 1: return None
    for _ in range(3):  # finer: whole numbers of steps over longer and longer ways
        n = [(x, round(x / q)) for x in d if x < 12 * q]; q = sum(x for x, _ in n) / max(1, sum(k for _, k in n))
    span = v[-1] - v[0]
    for reach in (30, 200, 1000):
        near = [x - v[len(v) // 2] for x in v if abs(x - v[len(v) // 2]) < reach * q]; s = sum(round(x / q) ** 2 for x in near)
        if s: q = sum(x * round(x / q) for x in near) / s
    off = [abs((x - v[len(v) // 2]) / q - round((x - v[len(v) // 2]) / q)) for x in v]
    return q if sum(o < .12 for o in off) > .95 * len(off) and q > 4 * floor else None


def _fits(values, step) -> float | None:
    """how well the values lie on steps of this size: 1 exactly, near 0 not at all; None with too few to say"""
    v = sorted(set(values))
    near = [x for x in v if abs(x - v[len(v) // 2]) < 500 * step]  # further away a tiny error in the step adds up
    if len(near) < 15:
        return None
    turn = [2 * math.pi * (x - near[0]) / step for x in near]
    return math.hypot(sum(map(math.cos, turn)), sum(map(math.sin, turn))) / len(near)


def other_unit(rows, episodes) -> dict[int, str]:
    """{episode: what}: a few episodes in radians among episodes in degrees, or the other way round. All joints have to be about 57 times too small, or too large"""
    far: dict = {}
    for r, e in zip(rows, episodes):
        if r:
            f = far.setdefault(e, [0.0] * len(r))
            if len(f) == len(r):
                for j, x in enumerate(r):
                    if abs(x) > f[j]: f[j] = abs(x)
    if len(far) < 5 or len({len(f) for f in far.values()}) > 1: return {}
    usual, turn, out = [sorted(c)[len(far) // 2] for c in zip(*far.values())], 180 / math.pi, {}
    for e, f in far.items():
        for by, what in ((turn, "smaller"), (1 / turn, "larger")):
            judged = [x * by / u for x, u in zip(f, usual) if u > (10 if by > 1 else 0.17)]
            small = f if by > 1 else usual
            if len(judged) >= 4 and max(small) < 2 * math.pi + 0.1 and sum(1 / 4 < r < 4 for r in judged) >= 0.8 * len(judged) and all(r * turn < turn * 8 for r in judged):
                out[e] = f"its numbers are about 57 times {what} than in the other episodes, as " + ("radians are among degrees" if by > 1 else "degrees are among radians")
    return out if len(out) <= 0.4 * len(far) else {}


def mixed(states, episodes, within=0.002) -> dict | None:
    """{"other": episodes on other steps than most, "none": episodes that move a lot and lie on no steps while most do, "read", "of"} or None"""
    by = {}
    for s, e in zip(states, episodes):
        if s:
            by.setdefault(e, []).append(s)
    if len(by) < 3: return None
    wide = min(len(x) for r in by.values() for x in r[:500]); sig, much = {}, {}
    for e, r in by.items():
        c = [[x[j] for x in r[:500]] for j in range(wide)]; sig[e] = [step_of(x) for x in c]; much[e] = [len(set(x)) >= 40 for x in c]
    usual = []
    for j in range(wide):
        v = sorted(q[j] for q in sig.values() if q[j]); m = v[len(v) // 2] if v else None
        usual.append(m if m and len(v) >= 3 and sum(abs(x - m) <= within * m for x in v) >= .7 * len(v) and len(v) >= .5 * sum(k[j] for k in much.values()) else None)
    if sum(u is not None for u in usual) < 3: return None
    other, none, read = [], [], 0
    for e, r in by.items():
        judged = []  # (off the usual steps?, on steps of its own?)
        for j, u in enumerate(usual):
            fit = _fits([x[j] for x in r[:500]], u) if u and much[e][j] else None
            if fit is not None:
                judged.append((fit < 0.5, sig[e][j] is not None))
        read += len(judged) >= 3
        if len(judged) >= 3 and sum(off for off, _ in judged) >= 0.9 * len(judged):
            (other if sum(own for _, own in judged) >= 0.5 * len(judged) else none).append(e)
    return {"other": other, "none": none, "read": read, "of": len(by), "steps": usual}
