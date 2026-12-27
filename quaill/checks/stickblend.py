"""Shared control: a person's commands and a planner's added together before the motors.

While the stick rests, the mixed topic is a fixed share of another recorded topic. That share is taken off everywhere
else, and the rest is looked at like any other topic (stickfed.py, stickpush.py). Needs the planner's own topic in the log.
"""
from __future__ import annotations

import bisect
import statistics

from .stickfed import MOVES, _off_rest, fed
from .stickpush import pushed
from .trace import NS, Trace

FRESH_NS = NS // 2  # how old the planner's last command may be
SAME = 0.02  # of the topic's top speed
SHARE = 0.9
MIN_REST = 40
MIN_VALUES = 8


def unmix(stick, tr: Trace) -> list[tuple[str, str, float, list]]:
    """(mixed topic, planner's topic, its share, the commands with that share taken off), best fit first"""
    times = [t for t, _ in stick]
    out = []
    for topic, cmds in sorted(tr.all.items()):
        for other, plan in sorted(tr.all.items()):
            if other == topic or len(plan) < MIN_REST:
                continue
            pt = [t for t, _ in plan]
            for between in (False, True):  # the planner's last command, or (planner faster than its recording) the value in between
                hit = _share(stick, times, cmds, plan, pt, between)
                if hit:
                    out.append((hit[0], topic, other, *hit[1:]))
    return [x[1:] for x in sorted(out, key=lambda x: -x[0])]


def _share(stick, times, cmds, plan, pt, between: bool) -> tuple[float, float, list] | None:
    """(how well it fits while the stick rests, the planner's share, the commands with it taken off)"""
    pairs = []
    for t, c in cmds:
        i = bisect.bisect_right(pt, t) - 1
        p = plan[i][1] if i >= 0 and t - pt[i] <= FRESH_NS else None
        if p and between and i + 1 < len(plan) and pt[i + 1] - pt[i] <= FRESH_NS:
            w = (t - pt[i]) / max(1, pt[i + 1] - pt[i])
            p = tuple(x + w * (y - x) for x, y in zip(p, plan[i + 1][1]))
        pairs.append((t, c, p))
    rest = [(c, p) for t, c, p in pairs if p and any(abs(x) > MOVES for x in p) and not _off_rest(stick, times, t)]
    if len(rest) < MIN_REST or len({p for _, p in rest}) < MIN_VALUES:
        return None
    share = statistics.median(c[k] / p[k] for c, p in rest for k in [max(range(6), key=lambda k: abs(p[k]))])
    if not 0.05 < abs(share) < 0.97:  # all of it is no mixture: the topic simply repeats the planner
        return None
    slack = [max(MOVES, SAME * max(abs(c[k]) for c, _ in rest)) for k in range(6)]
    fits = sum(all(abs(c[k] - share * p[k]) <= slack[k] for k in range(6)) for c, p in rest) / len(rest)
    if fits < SHARE:
        return None
    still = [max(MOVES, SAME * max(abs(c[k]) for _, c in cmds)) for k in range(6)]
    return fits, share, [(t, tuple(0.0 if abs(v := c[k] - share * p[k]) <= still[k] else v for k in range(6))) for t, c, p in pairs if p]


def blended(stick, tr: Trace, spans) -> tuple[str, str, float, list[tuple[int, int, int]]] | None:
    """(mixed topic, planner's topic, planner's share, stretches in `spans` where the stick added to it)"""
    for topic, other, share, left in unmix(stick, tr):
        alone = Trace(all={topic: left})
        f = fed(stick, alone, spans)
        p = None if f else pushed(stick, alone, spans)
        cuts = f[3] if f else p[2] if p else None
        if cuts:
            return topic, other, share, cuts
    return None
