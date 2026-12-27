"""Was an arm moved by a person? Look at the numbers of its commands, one value per joint.

A person moves an arm through another device: a leader arm, a SpaceMouse. Those count in fixed steps (many arm joints
have 4,096 to a turn), so every value is one of a few thousand, and the same ones come back again and again. A learned
policy or a planner usually sends free decimals that almost never come back.

Some models compute in short decimals (16 bits), and those are steps as well. They grow with the size of the number, a
sensor's don't: see growing().

The steps are learned from the log itself, joint by joint, from the values it returns to. Units and scale don't matter.
Then each command is asked: do its joints sit on the steps? By luck one joint does 4 times in 100.

None means it can't tell: too few values came back to learn steps from. That is so when nobody drove, and also when the
arm rounds everything it is sent: a step of 0.1 or 0.005 is somebody's rounding. Software that sends such steps itself, or replays a person's recording, looks like a person.
"""
from __future__ import annotations

import bisect
import math
from collections import Counter

from .stickgrid import _round_number

RETURNS = 3  # a value the log came back to this often
MIN_RETURNING = 30
MOST_VALUES = 6000
TOL = 0.02  # of one step
ON_STEPS = 0.9  # of the returning values
MIN_RANGE = 300  # steps a joint must cover: fewer is a rounded or an all-or-nothing value
MIN_JOINTS = 2
SMOOTH = 5  # commands looked at together
ENOUGH = 0.7
PART = 16
FINEST = 4e-6  # of the largest value: finer steps are the last digits a 32-bit number can hold, not a sensor
GROWS = 1.8  # steps from a sensor stay well below this, those of a model's 16-bit numbers well above
MIN_PARTS = 4
OTHERS = (1 / 350, 25 / 65535)  # a SpaceMouse; motors that report 16 bits over -12.5 to 12.5 radians
COUNTS = (4095, 4096, 16383, 16384)  # positions in one turn of common joint sensors
WHOLES = (360, 2 * math.pi, 200, 100, 2, 1)  # and what one turn is called: degrees, radians, -100 to 100, 0 to 100, -1 to 1, 0 to 1


def joint_steps(vals: list[float]) -> tuple[float, float, float] | None:
    """(step, offset, share of the returning values on it) or None"""
    runs = Counter(v for i, v in enumerate(vals) if not i or v != vals[i - 1])
    back = sorted(v for v, n in runs.most_common(MOST_VALUES) if n >= RETURNS)
    if len(back) < MIN_RETURNING:
        return None
    span = back[-1] - back[0]
    gaps = sorted(g for a, b in zip(back, back[1:]) if (g := b - a) > 1e-7 * span)
    if len(gaps) < 20:
        return None
    best = None
    for q in range(1, 8):
        first = gaps[len(gaps) * q // 10]
        near = gaps[bisect.bisect_left(gaps, 0.95 * first) : bisect.bisect_right(gaps, 1.05 * first)]
        if len(near) < 8:
            continue
        step, base = near[len(near) // 2], back[len(back) // 2]
        for reach in (8, 30, 100, 400, 1600, 10**9):  # the step gets more exact with distance
            on = [(k, v) for v in back[bisect.bisect_left(back, base - reach * step) : bisect.bisect_right(back, base + reach * step)] if abs(v - base - (k := round((v - base) / step)) * step) < 0.1 * step]
            if len(on) < 3 or len({k for k, _ in on}) < 2:
                break
            mk, mv = sum(k for k, _ in on) / len(on), sum(v for _, v in on) / len(on)
            new = sum((k - mk) * (v - mv) for k, v in on) / sum((k - mk) ** 2 for k, _ in on)
            if not 0.9 < new / step < 1.1:
                break
            step, base = new, mv - mk * new
        share = sum(_off(v, step, base) < TOL for v in back) / len(back)
        if best is None or share > best[2] + 0.02:
            best = (step, base, share)
    return best


def _off(v: float, step: float, base: float) -> float:
    x = (v - base) / step
    return abs(x - round(x))


def growing(vals: list[float], step: float, base: float) -> tuple[float, int]:
    """(score, parts): do the steps get bigger where the numbers are bigger? A model that computes in short decimals
    (16 bits) sends values on steps too, but those double in size as the number doubles: far from zero only every second,
    fourth, eighth step is ever used. A sensor's steps are the same everywhere, so odd and even counts turn up alike.
    The returning values are cut in parts by size. Per part the score is about 1 by luck, and PART when all counts are even."""
    runs = Counter(v for i, v in enumerate(vals) if not i or v != vals[i - 1])
    counts = [round((v - base) / step) for v in sorted(v for v, n in runs.items() if n >= RETURNS) if _off(v, step, base) < TOL]
    score, parts = 0.0, len(counts) // PART
    for i in range(parts):
        odd = sum(k % 2 for k in counts[i * PART : (i + 1) * PART])
        score += (2 * odd - PART) ** 2 / PART
    return score, parts


def _a_device(steps: list[float]) -> bool:
    """The same step on every joint is what a model that picks from a fixed number of levels sends too. Then it must be
    a step that devices have. Steps that differ from joint to joint come from each joint's own calibration."""
    if all(abs(math.log2(s) - round(math.log2(s))) < 1e-4 for s in steps):
        return False  # 1/2048 and its like are what a 16-bit number leaves of free decimals near its top
    if max(steps) > 1.001 * min(steps):
        return True
    return any(abs(steps[0] / (whole / count) - 1) < 2e-4 for count in COUNTS for whole in WHOLES) or any(abs(steps[0] / x - 1) < 2e-4 for x in OTHERS)


def person_moved(commands: list[tuple[float, ...]]) -> tuple[list[bool], dict[int, float]] | None:
    """(per command: a person?, joint -> step) or None when the log can't tell"""
    if len(commands) < MIN_RETURNING or not commands[0] or any(len(c) != len(commands[0]) for c in commands):
        return None
    good: dict[int, tuple[float, float]] = {}
    rest: dict[int, float] = {}
    for k in range(len(commands[0])):
        line = [c[k] for c in commands]
        g = joint_steps(line)
        if g and g[2] >= ON_STEPS and g[0] > FINEST * max(map(abs, line)) and not _round_number(g[0]) and not _round_number(math.degrees(g[0])) and (max(line) - min(line)) / g[0] > MIN_RANGE:
            good[k] = g[:2]
            rest[k] = Counter(line).most_common(1)[0][0]
    if len(good) < MIN_JOINTS or not _a_device([g[0] for g in good.values()]):
        return None
    size = [growing([c[k] for c in commands], *good[k]) for k in good]
    parts = sum(n for _, n in size)
    if parts < MIN_PARTS or sum(x for x, _ in size) > GROWS * parts:
        return None
    on = []
    for c in commands:
        told = [k for k in good if c[k] != rest[k]]  # standing at rest is on the steps whoever does it
        on.append(sum(_off(c[k], *good[k]) < TOL for k in told) / len(told) if len(told) >= MIN_JOINTS else None)
    out, last = [], False
    for i in range(len(on)):
        near = [x for x in on[max(0, i - SMOOTH // 2) : i + SMOOTH // 2 + 1] if x is not None]
        last = sum(near) / len(near) > ENOUGH if near else last
        out.append(last)
    return out, {k: g[0] for k, g in good.items()}
