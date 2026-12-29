"""A joystick was moved. Did the robot heed it?

The other checks say which commands a stick made. That is not yet driving: many robots choose between a planner and a joystick, and leave out
the one that isn't in charge. So each stretch is held against what the motors were sent. Where they were sent something else, or where the log
doesn't show which of two topics they followed, nobody is called a driver and nobody is cleared: the answer is that it can't tell, and why.

Three cases:
  another   the motors' topic repeated another topic, or two topics sent different commands at once and none is known to be the motors'
  speed     one trigger, only ever pulled one way, while the commands also turn both ways: it made the robot faster or slower, and something else steered
  program   joystick-type messages without a single button that never rest in one place: a program's own numbers often look like that

A smoothed or limited command isn't repeated to the digit. So a topic that moves the way the stick's does is never "another", and neither is one
that the wheels answered.
"""
from __future__ import annotations

import bisect
from collections import Counter

from .stick import _line, _spread
from .stickfed import MIN_TAP, MOVES
from .trace import GRID_NS, LAG_NS, NS, Trace, series

OTHERS = 0.9  # of the motors' moving commands in the stretch repeat other topics
MINE = 0.1  # or this many repeat the stick's
ALIKE = 0.7  # correlation from which two topics are the same drive, delayed and smoothed
SURE_ALIKE = 0.9  # and in less than ENOUGH_NS: two drives of a few seconds agree by chance now and then
ENOUGH_NS = 20 * NS
CLOSER = 0.05  # another topic goes with the motors' better than the stick's by this much: then it was that one
LAGS = range(0, 11)  # grid steps: up to a second
FEWEST = 20  # grid steps
STILL = 0.01  # m/s or rad/s: no shape to compare
RATIOS = 20  # different curves driven: more than buttons can choose
BOTH_WAYS = 0.1
RESTS = 0.02  # of a joystick's messages show it at rest, at the least


def _part(rows, a: int, b: int) -> list:
    return rows[bisect.bisect_left(rows, a, key=lambda x: x[0]) : bisect.bisect_right(rows, b, key=lambda x: x[0])]


def _moves(rows) -> list:
    return [x for x in rows if any(abs(v) > MOVES for v in x[1])]


def alike(src, out, cuts, both: bool = False) -> float:
    """how well `out` goes with `src` up to a second earlier, over all cuts together. both: forward and turning, and not only the better one"""
    parts = []
    for a, b in cuts:
        n = (b + NS - a) // GRID_NS
        parts.append((series(src, a - LAGS[-1] * GRID_NS, n + LAGS[-1]), series(out, a, n), n))
    best = 0.0
    for lag in LAGS:
        pairs = [(s[k + LAGS[-1] - lag], o[k]) for s, o, n in parts for k in range(n)]
        pairs = [(x, y) for x, y in pairs if x and y]
        fits = []
        for c in (0, 1) if len(pairs) >= FEWEST else ():
            x, y = [p[c] for p, _ in pairs], [q[c] for _, q in pairs]
            if min(_spread(x), _spread(y)) > STILL:
                fits.append(abs(_line(x, y)[0]))
        if fits:
            best = max(best, min(fits) if both else max(fits))
    return best


def goes_with(tr: Trace, topic: str, out, spans, both: bool = False) -> bool:
    """may `out` be this topic's commands, delayed and smoothed? Not if they agree no better than two drives do by chance, and not if another topic explains it better"""
    mine = tr.all.get(topic, [])
    if alike(mine, out, spans, both) < (ALIKE if sum(b - a for a, b in spans) >= ENOUGH_NS else SURE_ALIKE):
        return False
    close = alike(mine, out, spans, True) + CLOSER
    return not any(alike(v, out, spans, True) > close and alike(mine, v, spans, True) < SURE_ALIKE for t, v in tr.all.items() if t != topic and v is not out)


def known(tr: Trace) -> bool:
    """is it known which topic is the motors'? Two that only happen to agree now and then don't show it"""
    return bool(tr.told) or bool(tr.sink) and 2 * len({t for h in tr.hits.values() for t, _ in h}) >= len(tr.moving)


def _instead(tr: Trace, topic: str, a: int, b: int) -> str | None:
    """the topic that the motors followed, or may have followed, instead of this one"""
    if known(tr):
        if topic == tr.sink or topic in tr.told:
            return None
        lo, hi = a - LAG_NS, b + LAG_NS
        sent = _part(tr.all.get(tr.sink, []), lo, hi)
        moving = _moves(sent)
        if len(moving) < MIN_TAP or len(_part(tr.hits.get(topic, []), lo, hi)) >= max(MIN_TAP, MINE * len(moving)):
            return None
        theirs = {t: {x for x, _ in _part(h, lo, hi)} for t, h in tr.hits.items() if t != topic}
        if not theirs or len(set().union(*theirs.values())) < OTHERS * len(moving):
            return tr.sink  # neither this topic's numbers nor all another's: smoothed on the way, and whose they were only the shape can show
        return max(sorted(theirs), key=lambda t: len(theirs[t]))
    busy = {}
    for t, v in tr.all.items():
        sent = _part(v, a, b) if t != topic else []
        if len(_moves(sent)) >= max(MIN_TAP, len(sent) / 2):
            busy[t] = len(sent)
    return max(sorted(busy), key=lambda t: busy[t]) if busy else None


def heeded(tr: Trace, topic: str, cuts, wheels=()) -> tuple[list, list]:
    """(the cuts in which the motors may be said to have followed this topic, [(from, to, what they followed instead)]).
    wheels: measured speeds in the shape of commands, one list per topic"""
    kept, by = [], {}
    for c in cuts:
        other = _instead(tr, topic, c[0], c[1])
        if other is None:
            kept.append(c)
        else:
            by.setdefault(other, []).append(c)
    loose = []
    for other, part in by.items():
        spans = [(c[0], c[1]) for c in part]
        ways = [tr.all[t] for t in {other, tr.sink}] if known(tr) else [v for t, v in tr.all.items() if t != topic]
        if any(goes_with(tr, topic, out, spans, bool(tr.told)) for out in (*ways, *wheels)):
            kept += part
        else:
            loose += [(a, b, other) for a, b in spans]
    return sorted(kept), sorted(loose)


def only_speed(stick, cmds) -> bool:
    """One axis moves, one way from its rest, and while it is pulled the commands turn left and right in many curves: it can't have steered."""
    if not stick or len({len(a) for _, a in stick}) != 1:
        return False
    lines = [x for x in zip(*(a for _, a in stick)) if max(x) - min(x) > 0.05]
    if len(lines) != 1:
        return False
    rest = Counter(round(v, 2) for v in lines[0]).most_common(1)[0][0]
    ends = min(lines[0]), max(lines[0])
    if min(abs(rest - e) for e in ends) > 0.02:
        return False
    times, pull = [t for t, _ in stick], [abs(v - rest) > 0.05 for v in lines[0]]
    turning = [c for t, c in cmds if abs(c[2]) > 10 * MOVES and (i := bisect.bisect_right(times, t) - 1) >= 0 and pull[i]]
    if len(turning) < 2 * RATIOS or min(sum(c[2] > 0 for c in turning), sum(c[2] < 0 for c in turning)) < BOTH_WAYS * len(turning):
        return False
    return len({round(c[3] / c[2], 1) for c in turning}) >= RATIOS


def no_joystick(messages, topic: str) -> bool:
    """not one button in any message, and no position that it comes back to"""
    seen, n = Counter(), 0
    for m in messages:
        if m.topic == topic and m.data is not None and isinstance(b := m.body(), dict):
            if b.get("buttons"):
                return False
            seen[tuple(b.get("axes") or ())] += 1
            n += 1
    return n >= 50 and seen.most_common(1)[0][1] < RESTS * n
