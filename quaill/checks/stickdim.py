"""Traces of a person's hands that stickgrid.py misses, when no joystick or keyboard was recorded.

  curves    many joystick programs bend the stick: gentle in the middle, fast at the end. Bent back by the usual formulas, the speeds are
            evenly spaced again.
  keyboard  the usual ROS keyboard program (teleop_twist_keyboard) makes the speed exactly 10% higher or lower with each press.

Speeds of a stick with noise on top were tried too and left out: few were found, and now and then honest ones were named.
"""
from __future__ import annotations

import math
from collections.abc import Callable

from .stickbend import bends
from .stickfed import MOVES

PRESSES = 4


def _rooted(a: float) -> Callable[[float], float]:
    """undoes y = a x^3 + (1 - a) x, for 0..1"""

    def back(y: float) -> float:
        x = y
        for _ in range(40):
            d = (a * x**3 + (1 - a) * x - y) / (3 * a * x * x + 1 - a or 1e-9)
            x = min(1.0, max(0.0, x - d)) if x - d > 0 else x / 2
            if abs(d) < 1e-13:
                break
        return x

    return back


CURVES: list[tuple[str, Callable[[float], float]]] = [("squared", math.sqrt), ("cubed", lambda y: y ** (1 / 3)), ("to the power of 1.5", lambda y: y ** (2 / 3)), ("to the power of 4", lambda y: y**0.25)]
CURVES += [(f"{n * 5}% cubed", _rooted(n / 20)) for n in range(1, 20)]


def unbent(line: list[float], judge) -> tuple[float, int, int, str] | None:
    """(step, values on the steps, values, words) if a usual curve lies over the steps of a stick"""
    top = max(map(abs, line), default=0.0)
    if top <= 10 * MOVES:
        return None
    known = {v: abs(v) / top for v in set(line)}
    if not 12 <= len(known) <= 700:
        return None
    for name, back in [*CURVES, *bends(list(known.values()))]:
        flat = {v: back(y) for v, y in known.items()}
        n, step, of = judge([[flat[v] for v in line]])
        if n and n >= 12:
            return step, n, of, f"bent back by a joystick curve ({name}), {n} of the {of} different speeds on it are evenly spaced, as many steps as a gamepad's stick has. A planner's numbers normally have no such steps"
    return None


def pressed(cmds: list) -> tuple[float, int, int, str] | None:
    """speeds that go up and down by exactly 10%"""
    best = None
    for k in range(6):
        seen, times = [], []
        for t, c in cmds:
            v = abs(c[k])
            if v > MOVES and (not seen or abs(v - seen[-1]) > 1e-7 * v):
                seen.append(v)
                times.append(t)
        steps = [round(math.log(b / a) / math.log(1.1)) if b > a else round(math.log(b / a) / math.log(0.9)) for a, b in zip(seen, seen[1:])]
        on = [1 <= n <= 30 and abs(b / a / ((1.1 if b > a else 0.9) ** n) - 1) < 1e-6 for a, b, n in zip(seen, seen[1:], steps)]
        if len(on) < PRESSES or len(set(seen)) < PRESSES or sum(on) < 0.9 * len(on):
            continue
        gaps = sorted(b - a for a, b in zip(times[1:], times[2:]))
        if gaps and gaps[-1] < 1.5 * gaps[0]:
            continue  # like a clock: a program that speeds up
        if best is None or sum(on) > best[1]:
            best = (0.1, sum(on), len(on), f"the speed on it changes by exactly 10% at a time, up or down ({sum(on)} of {len(on)} changes), at no fixed pace. That is what the usual ROS keyboard program does when a person presses its speed keys")
    return best


def dim(cmds: list, judge) -> tuple[float, int, int, str] | None:
    if hit := pressed(cmds):
        return hit
    lines = [[c[k] for _, c in cmds] for k in range(6)]
    lines = [x for x in lines if max(map(abs, x), default=0.0) > 10 * MOVES]
    moving = sum(any(abs(v) > MOVES for v in c) for _, c in cmds)
    # one direction can't speak for a topic that mostly does something else
    parts = [p for line in lines for p in ([max(v, 0.0) for v in line], [min(v, 0.0) for v in line]) if sum(abs(v) > MOVES for v in p) >= 0.3 * moving]
    for line in lines + parts:
        if hit := unbent(line, judge):
            return hit
    return None
