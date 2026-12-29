"""Do a topic's commands sit on the steps of a joystick, when no joystick was recorded?

Many gamepads report about 127 positions from rest to full stick. Speed = gain x position, so the commands made from
one can only take evenly spaced values, about a hundredth of the top speed apart. A planner's numbers have no such steps.

The dead zone in the middle is cut out and the rest stretched, which moves all steps a little: counted down, they miss
zero. Software that picks speeds from a table or counts wheel ticks makes even steps too, but those go through zero.

Also not counted: round numbers (rounding to 0.01), changes of one step at a time (an acceleration limit), and fewer or
more steps than a gamepad has. Sticks with 65,536 positions are looked for the same way, 300 times finer; there, steps
through zero count too if there are exactly 32,767 or 32,768 of them.

Two kinds of smoothing between stick and motors don't hide the steps. A limit on the acceleration only changes the ramps:
while the stick is held, the speed is the stick's own (`held`). A filter that goes a fixed share of the way with every
message gives that share away as it settles, and can then be calculated backwards (`unfiltered`).

Finding no steps means nothing: a curved response, other smoothing, noise and a keyboard leave none. Finding them is not proof:
software that sends speeds as 16-bit numbers, or copies a list made with a stick, looks the same.
"""
from __future__ import annotations

import bisect
import math
from collections import Counter
from dataclasses import replace

from .stickdim import dim
from .stickfed import MOVES, fed_stretches
from .trace import Trace

FEWEST, MOST = 80, 260  # steps between rest and full stick; five kinds of controller had 87, 97, 114, 122-128 and 248
TOL = 0.01  # of one step: the driver's rounding
SHIFT = 0.03  # of one step: how far the steps must miss zero
MIN_VALUES = 6
SHARE = 0.9
FINE = (26000, 32769)  # the same for a stick with 65,536 positions
FINE_TOL = 0.05
FINE_VALUES = 15
FINE_LOOK = 300
ODDS = 1e-6
COVER = 0.8  # of a topic's moving commands
ONE_WAY = 0.3  # or this many, when one direction fits without exception
HOLD = 3  # messages
ONE_GRID = ("one grid",)  # added to a topic's result when software that picks from a list of speeds is as likely
JUMPS = 4  # different sizes of change; an acceleration limit has one or two


def _fit(vals: list[float], top: float, fewest: int = FEWEST, most: int = MOST, reaches=(6, 25, 200, 600), tol: float = TOL) -> tuple[float, float, int] | None:
    """(step, offset, values on the grid): best even spacing of the size a gamepad has"""
    best = None
    lo, hi = top / most, top / fewest
    pairs = [(a, b) for a, b in zip(vals, vals[1:]) if b - a > 0.5 * lo]
    pairs = sorted(pairs, key=lambda p: p[1] - p[0])[:12]
    seen = set()
    for a, b in pairs:
        for m in range(max(1, math.ceil((b - a) / hi)), int((b - a) / lo) + 1):
            step, base, on = (b - a) / m, a, []
            for reach in reaches:  # widen while refining: the spacing gets more exact with distance
                far, near = reach * step, 3 * tol * step
                on = []
                for v in vals[bisect.bisect_left(vals, base - 1.001 * far) : bisect.bisect_right(vals, base + 1.001 * far)]:  # vals are in order
                    if abs(v - base) <= far:
                        k = round((v - base) / step)
                        if abs(v - base - k * step) <= near:
                            on.append((k, v))
                if len(on) < 2 or on[0][0] == on[-1][0]:
                    break
                mk, mv = sum(k for k, _ in on) / len(on), sum(v for _, v in on) / len(on)
                step = sum((k - mk) * (v - mv) for k, v in on) / sum((k - mk) ** 2 for k, _ in on)
                base = mv - mk * step
            if not lo <= step <= hi or (key := round(top / step, 1)) in seen:
                continue
            seen.add(key)
            n, spare = 0, len(vals) - (best[2] if best else -1)
            for v in vals:
                x = (v - base) / step
                if abs(x - round(x)) <= tol:
                    n += 1
                else:
                    spare -= 1
                    if spare <= 0:  # can't beat the best any more
                        break
            if spare > 0:
                best = (step, base, n)
    return best


def _fine(vals: list[float], top: float) -> tuple[float, int, int] | None:
    """(step, values on the steps, values compared) for a stick with 65,536 positions. Speeds are stored with enough digits to see it."""
    if len(vals) < FINE_VALUES:
        return None
    if len(vals) > FINE_LOOK:  # the part where values lie closest is where steps are easiest to see
        i = min(range(len(vals) - FINE_LOOK), key=lambda i: vals[i + FINE_LOOK] - vals[i])
        vals = vals[i : i + FINE_LOOK]
    hit = _fit(vals, top, *FINE, tuple(12 * 3**k for k in range(9)), FINE_TOL)
    if not hit:
        return None
    step, base, n = hit
    miss = abs(base / step - round(base / step))
    whole = any(abs(top / step - m) < 0.3 for m in (32767, 32768))
    odds = 1e7 * math.comb(len(vals), n) * (2 * FINE_TOL) ** (n - 2)
    if n < SHARE * len(vals) or odds > ODDS or (miss < 2 * FINE_TOL and not whole):
        return None
    return step, n, len(vals)


def _round_number(x: float) -> bool:
    """0.01, 0.005, 0.0025: somebody chose this step"""
    y = x / 10 ** math.floor(math.log10(x))
    return min(abs(y * k - round(y * k)) for k in (1, 2, 4)) < 0.004


def _limit(line: list[float], times: list[int], near: float) -> list[bool]:
    """which changes are as fast as an acceleration limit allows: the one size, per message or per second, that most of them have"""
    best: list[bool] = [False] * len(line)
    for per_second in (False, True):
        size = [0.0] + [abs(b - a) / (max(1, u - t) / 1e9 if per_second else 1) if abs(b - a) > near else 0.0 for a, b, t, u in zip(line, line[1:], times, times[1:])]
        order = sorted(x for x in size if x)
        most, usual, j = 0, 0.0, 0
        for i, x in enumerate(order):
            while x > order[j] * 1.002:
                j += 1
            if i - j + 1 > most:
                most, usual = i - j + 1, order[(i + j) // 2]
        if most >= max(20, 0.1 * len(order)):
            hit = [x > 0 and abs(x - usual) <= 0.002 * usual for x in size]
            best = max(best, hit, key=sum)
    return best


def held(cmds: list) -> tuple[list, int]:
    """the commands with only the speeds that stayed the same for HOLD messages, each until the next one, and how many are explained by them: held, or on the way
    from one to the next as fast as the acceleration limit allows"""
    times = [t for t, _ in cmds]
    lines, clear = [], [True] * len(cmds)
    for k in range(6):
        line = [c[k] for _, c in cmds]
        near = 1e-5 * (max(map(abs, line), default=0.0) or 1.0)
        ramp = _limit(line, times, near)
        out = [0.0] * len(line)
        i = 0
        while i < len(line):
            j = i
            while j + 1 < len(line) and abs(line[j + 1] - line[j]) <= near:
                j += 1
            stays = j - i + 1 >= HOLD
            out[i : j + 1] = [line[(i + j) // 2] if stays else out[i - 1] if i else 0.0] * (j - i + 1)
            for n in range(i, j + 1):  # the last bit of the way is shorter than the others
                clear[n] = clear[n] and (stays or ramp[n] or n > 0 and ramp[n - 1])
            i = j + 1
        lines.append(out)
    return [(t, tuple(line[i] for line in lines)) for i, t in enumerate(times)], sum(e and any(abs(v) > MOVES for v in c) for e, (_, c) in zip(clear, cmds))


def unfiltered(cmds: list) -> list | None:
    """the commands before a filter y += share * (x - y), if one was there: while x stays the same, every change is (1 - share) of the last"""
    out, shares = [list(c) for _, c in cmds], []
    for k in range(6):
        line = [c[k] for _, c in cmds]
        top = max(map(abs, line), default=0.0)
        if top <= 10 * MOVES:
            continue
        d = [b - a for a, b in zip(line, line[1:])]
        ratios = sorted(b / a for a, b in zip(d, d[1:]) if abs(a) > 1e-4 * top and 0.02 < b / a < 0.995)
        best = (0, 0.0)
        j = 0
        for i, x in enumerate(ratios):  # the most that lie together
            while x - ratios[j] > 2e-4:
                j += 1
            best = max(best, (i - j + 1, ratios[(i + j) // 2]))
        if best[0] < max(20, 0.1 * len(ratios)):
            return None
        shares.append(best[1])
        keep = best[1]
        for i in range(1, len(line)):
            x = (line[i] - keep * line[i - 1]) / (1 - keep)
            out[i][k] = x if abs(x) > 1e-4 * top else 0.0
    return [(t, tuple(v)) for (t, _), v in zip(cmds, out)] if shares else None


def stick_steps(tr: Trace, only=None) -> dict[str, tuple]:
    """topic -> (step, values that sit on the steps, values compared), also through the two kinds of smoothing above"""
    out = _stick_steps(tr, only)
    for topic, cmds in sorted(tr.all.items()):
        if topic in out or only is not None and topic not in only or len(cmds) < 100:
            continue
        if (before := unfiltered(cmds)) and (hit := _stick_steps(replace(tr, all={topic: before}))):
            out[topic] = hit[topic]
            continue
        if hit := dim(cmds, _judge):
            out[topic] = hit
            continue
        same, explained = held(cmds)
        if explained < COVER * sum(any(abs(v) > MOVES for v in c) for _, c in cmds):
            continue  # a planner's topic with a person's few commands in it, or a stick that never rested
        if hit := _stick_steps(replace(tr, all={topic: same})):
            out[topic] = hit[topic]
    return out


def _stick_steps(tr: Trace, only=None) -> dict[str, tuple[float, int, int]]:
    """topic -> (step, values that sit on the steps, values compared)"""
    out: dict[str, tuple[float, int, int]] = {}
    for topic, cmds in sorted(tr.all.items()):
        if only is not None and topic not in only:
            continue
        whole = []  # every direction as a share of its own top speed: one stick, one spacing
        parts = []
        for k in range(6):
            line = [c[k] for _, c in cmds]
            top = max(map(abs, line), default=0.0)
            if top <= 10 * MOVES:
                continue
            whole.append([v / top for v in line])
            parts += [[line], [[max(v, 0.0) for v in line]], [[min(v, 0.0) for v in line]]]
        moving = sum(any(abs(v) > MOVES for v in c) for _, c in cmds)
        made: set[int] = set()  # commands in a part that sits on the steps
        full = 0  # most commands of one direction, both ways, that all sit on the steps
        best = None
        for q, part in enumerate(parts + ([whole] if len(whole) > 1 else [])):
            n, step, of = _judge(part)
            if n:
                if q % 3 == 0 and n == of:
                    full = max(full, sum(abs(v) > MOVES for line in part for v in line))
                made.update(i for line in part for i, v in enumerate(line) if abs(v) > MOVES)
                if best is None or n > best[1]:
                    best = (step, n, of)
        # A planner's topic with a person's few commands in it is not the stick's topic.
        if best and (len(made) >= COVER * moving or full >= ONE_WAY * moving):
            out[topic] = (*best, *(ONE_GRID if _one_grid(cmds) else ()))
    return out


def _one_grid(cmds: list) -> bool:
    """Do the speeds of every direction lie on one row of even steps, straight through from backwards to forwards, and is it never at zero?
    A list of 256 speeds from lowest to highest does that. A stick comes to rest at zero, and its dead zone shifts the two sides apart."""
    seen = False
    for k in range(6):
        line = [c[k] for _, c in cmds]
        top = max(map(abs, line), default=0.0)
        if top <= 10 * MOVES:
            continue
        if sum(abs(v) < 1e-6 * top for v in line) > 0.001 * len(line):
            return False
        vals: list[float] = []
        for v in sorted(set(line)):
            if not vals or v - vals[-1] > 5e-6 * top:
                vals.append(v)
        reach = vals[-1] - vals[0]
        if vals[0] >= 0 or vals[-1] <= 0:
            seen = True  # one way only, and never a stop
            continue
        if not MIN_VALUES <= len(vals) <= 2 * MOST:
            continue
        hit = _fit(vals, reach, FEWEST // 2, 2 * MOST)
        if not hit or hit[2] < SHARE * len(vals):
            return False
        seen = True
    return seen


def grid_stretches(tr: Trace, spans) -> dict[str, tuple[tuple[float, int, int], list[tuple[int, int, int]]]]:
    """topic -> (steps, stretches in `spans` where its commands moved the robot). Inputs before the motor topic."""
    inputs = {t for t in tr.hits if t != tr.sink}
    out = {}
    for only in (inputs, {tr.sink} if tr.sink else set(tr.all)):
        for topic, steps in stick_steps(tr, only).items():
            cuts = fed_stretches(tr, topic, spans, different=2)
            if cuts:
                out[topic] = (steps, cuts)
        if out:
            break
    return out


def _judge(lines) -> tuple[int, float, int]:
    top = max(abs(v) for line in lines for v in line)
    if top <= 10 * MOVES:
        return 0, 0.0, 0
    near = 5e-6 * top
    vals: list[float] = []
    for v in sorted({abs(v) for line in lines for v in line if MOVES < abs(v) < 0.995 * top}):
        if not vals or v - vals[-1] > near:
            vals.append(v)
    hit = _fit(vals, top) if MIN_VALUES <= len(vals) <= MOST else None
    if not hit or hit[2] < SHARE * len(vals):
        fine = _fine(vals, top) if len(lines) == 1 else None
        return (fine[1], fine[0], fine[2]) if fine else (0, 0.0, 0)
    step, base, n = hit
    miss = abs(base / step - round(base / step))
    odds = 12 * MOST * math.comb(len(vals), n) * (2 * TOL) ** (n - 2)  # two values can always be fitted
    if n < SHARE * len(vals) or odds > ODDS or miss < SHIFT or _round_number(step):
        return 0, 0.0, 0
    sizes = Counter(round(abs(b - a) / step) for line in lines for a, b in zip(line, line[1:]) if a and b and abs(b - a) > near)
    if len(sizes) < JUMPS or sizes[1] > 0.8 * sum(sizes.values()):
        return 0, 0.0, 0
    return n, step, len(vals)
