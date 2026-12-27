"""Commands of a person's arm that were changed afterwards: noise on top, or smoothed.

armgrid.py wants a leader arm's commands to sit exactly on the steps its sensor counts in. A little noise ends that, and so does smoothing.
But the arm that was led often has the same kind of sensor, and its readings in the log still tell the size of a step. So ask of every
command where between two steps it lies. Free numbers lie anywhere. A person's commands still gather around one place, up to noise of
about 0.4 of a step; and averaged over a few frames, they lie on a fraction of it. Every step has one vote per joint, however often the arm rested there.

Not said when the commands are the arm's own readings, moved in time, averaged, or off by a fixed amount: software makes such commands too.
"""
from __future__ import annotations

import math

from .armgrid import FINEST, MIN_RANGE, joint_steps

TAU = 2 * math.pi
MOST = 40000  # commands looked at
FEWEST = 1500
VOTES = 16.0  # chance reaches this on one joint about once in a million, all parts together
PARTS = (1, 2, 3, 4, 5, 7, 9)  # averaged over n frames, the commands lie on every n-th part of a step
FOR_PARTS = 5000  # commands: averaged ones lie on the parts exactly, so few are enough
MIN_JOINTS = 3
SHARE = 0.5  # of the joints that can be asked
COPIES = 0.8  # of the moving frames; real copies had all of them, most people's under 0.3


def _short(step: float) -> bool:
    """0.001, 0.0005, 0.1: decimals that somebody rounded to, not a sensor"""
    y = step / 10 ** math.floor(math.log10(step))
    return min(abs(y * k - round(y * k)) for k in (1, 2, 4)) < 0.004


def _votes(vals: list[float], step: float) -> float:
    at: dict[int, list[float]] = {}
    for v in vals:
        f = v / step
        x = at.setdefault(math.floor(f), [0.0, 0.0, 0])
        a = TAU * (f - math.floor(f))
        x[0] += math.cos(a)
        x[1] += math.sin(a)
        x[2] += 1
    c, s = sum(x[0] for x in at.values()), sum(x[1] for x in at.values())
    return (c * c + s * s) / sum(max(x[0] ** 2 + x[1] ** 2, x[2]) for x in at.values())


def _from_readings(actions, states, steps: dict[int, float]) -> bool:
    """are the commands the arm's own readings, a little earlier or later, perhaps averaged over a few frames?"""
    n = len(actions)
    some = range(24, n - 24, max(1, (n - 48) // 3000))
    lines = {j: [s[j] for s in states] for j in steps}
    for wide in (1, 3, 5, 9):
        half = wide // 2
        if wide > 1:
            means = {j: [sum(v[max(0, i - half) : i + half + 1]) / len(v[max(0, i - half) : i + half + 1]) for i in range(n)] for j, v in lines.items()}
        else:
            means = lines
        for lag in range(-3, 16):
            shares = []
            for j, step in steps.items():
                v = means[j]
                off = sorted(actions[i][j] - v[i + lag] for i in some if abs(v[i + lag + 1] - v[i + lag - 1]) > step)
                if len(off) >= 30:
                    mid = off[len(off) // 2]
                    shares.append(sum(abs(x - mid) < 1.5 * step for x in off) / len(off))
            if shares and sorted(shares)[len(shares) // 2] >= COPIES:
                return True
    return False


def gathers(actions, states) -> dict | None:
    """{"joints": that gather, "of": joints that could be asked, "changed": no longer exactly on the steps} when most do, else None. A row per frame, the same joints in both"""
    if not actions or not states or len(actions) != len(states) or len(actions) < FEWEST or not actions[0] or len(actions[0]) != len(states[0]):
        return None
    actions, states = actions[:MOST], states[:MOST]
    steps, hits = {}, 0
    for j in range(len(actions[0])):
        found = joint_steps([s[j] for s in states])
        if not found or found[2] < 0.9 or _short(found[0]) or _short(math.degrees(found[0])) or found[0] < FINEST * max(abs(s[j]) for s in states):
            continue
        line = [a[j] for a in actions]
        if max(line) - min(line) < MIN_RANGE / 6 * found[0]:
            continue
        steps[j] = found[0]
        hits += any(_votes(line if n == 1 else line[:FOR_PARTS], found[0] / n) > VOTES for n in PARTS)
    if hits < MIN_JOINTS or hits < SHARE * len(steps) or _from_readings(actions, states, steps):
        return None
    whole = 0
    for j, step in steps.items():  # still exactly on the steps? Then nothing was changed, and armgrid.py was only unsure about something else
        own = joint_steps([a[j] for a in actions])
        whole += bool(own and own[2] >= 0.9 and any(abs(own[0] / step / x - 1) < 1e-3 for x in (0.5, 1, 2)))
    return {"joints": hits, "of": len(steps), "changed": whole < SHARE * len(steps)}
