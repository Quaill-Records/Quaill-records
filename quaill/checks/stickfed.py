"""Which command topic does a joystick feed? Judged over the whole log, so one longer drive also explains a later tap.

People often drive in taps of a few seconds. Such a tap has too little in it for the shape or timing checks in stick.py.
But the topic it goes through can be recognised from everything else the log holds: its command is a function of the
stick. The same stick position gives the same number, in every push, whatever the curve, the timer or the delay of the
teleop node. A person copying the robot by hand cannot repeat that to 2% of the range, and a trigger that only allows the
robot to drive itself gives many commands for one position.

Not seen: commands smoothed before they reach any recorded topic, a stick that was not recorded (stickgrid.py looks for that), a stick pushed only a
couple of times or only to its stops, and a topic that carries mostly somebody else's commands.
"""
from __future__ import annotations

import bisect

from .trace import NS, Trace

ANOTHER_PUSH_NS = 700_000_000  # predict a command only from stick positions seen in another push
NEAR = 0.1  # of the axis range used
SAME = 0.02  # of the command range used
MIN_INNER = 12  # positions between rest and full that could be compared
FUNCTION_SHARE = 0.9
FUNCTION_LIFT = 0.2  # better than with the stick moved in time by this much
LINE_SHARE = 0.8  # one straight line for the whole log is a much harder thing to hit, so a few late commands are allowed
LINE_LIFT = 0.5
PURE = 0.9  # share of a topic's moving commands sent while the stick was off its rest position
REST = 0.02
PIECE_NS = 1200 * NS  # long logs are judged in pieces: a driver may change the speed setting or the controller
STICK_OLD_NS = 1_500_000_000
SHIFTS = (-NS, -3 * NS // 10, -NS // 10, NS // 10, 3 * NS // 10, NS)
DELAYS = tuple(ms * 1_000_000 for ms in (0, 5, 10, 20))  # a teleop node may answer late. Not longer: a person copying the robot a little ahead of it looks like a long delay
MAX_POINTS = 3000
MOVES = 1e-3
TAP_GAP_NS = 2 * NS
MIN_TAP = 3  # moving commands in a stretch
MIN_MOVING = 5  # different moving commands over all stretches


def _function(stick, times, cmds, ax: int, comp: int, shift: int) -> tuple[int, float]:
    """(positions compared, share within 2% of what the same position gave in another push)"""
    pts, last = [], None
    for t, c in cmds:
        i = bisect.bisect_right(times, t - shift) - 1
        if i < 0 or t - shift - times[i] > STICK_OLD_NS or len(stick[i][1]) <= ax:
            continue
        p = (stick[i][1][ax], c[comp])
        if p != last:
            pts.append((*p, t))
            last = p
    if len(pts) < MIN_INNER:
        return 0, 0.0
    lo, hi = min(p[0] for p in pts), max(p[0] for p in pts)
    span = max(p[1] for p in pts) - min(p[1] for p in pts)
    if hi - lo < 0.1 or span < 0.02:
        return 0, 0.0
    top = max(abs(lo), abs(hi))
    inner = sorted(p for p in pts if 0.04 * top < abs(p[0]) < 0.97 * top)  # at rest and at full stick anybody agrees
    if len(inner) > MAX_POINTS:
        inner = inner[:: len(inner) // MAX_POINTS + 1]
    n = ok = 0
    for k, (a, c, t) in enumerate(inner):
        near = []
        for step in (-1, 1):
            j = k + step
            while 0 <= j < len(inner) and abs(inner[j][0] - a) < NEAR * (hi - lo):
                if abs(inner[j][2] - t) > ANOTHER_PUSH_NS:
                    near.append(inner[j])
                    break
                j += step
        if not near:
            continue
        if len(near) == 1 or near[0][0] == near[1][0]:
            guess = near[0][1]
        else:
            (x0, y0, _), (x1, y1, _) = near
            guess = y0 + (y1 - y0) * (a - x0) / (x1 - x0)
        if max(abs(guess), abs(c)) <= 0.05 * span:
            continue  # "stop" agrees with "stop" on any robot
        n += 1
        ok += abs(guess - c) <= SAME * span
    return n, ok / n if n else 0.0


def _line(stick, times, cmds, ax: int, comp: int, shift: int) -> tuple[int, float]:
    """(positions compared, share of them on the one line command = gain x stick). Most teleop nodes are exactly that. A
    late command spoils only itself here, where in _function it also spoils the positions next to it."""
    pts, last = [], None
    for t, c in cmds:
        i = bisect.bisect_right(times, t - shift) - 1
        if i < 0 or t - shift - times[i] > STICK_OLD_NS or len(stick[i][1]) <= ax:
            continue
        p = (stick[i][1][ax], c[comp])
        if p != last:
            pts.append(p)
            last = p
    if len(pts) < MIN_INNER:
        return 0, 0.0
    top, span = max(abs(a) for a, _ in pts), max(c for _, c in pts) - min(c for _, c in pts)
    inner = [(a, c) for a, c in pts if 0.04 * top < abs(a) < 0.97 * top]
    if top < 0.1 or span < 0.02 or len(inner) < MIN_INNER:
        return 0, 0.0
    gain = sorted(c / a for a, c in inner)[len(inner) // 2]
    if abs(gain) * top < 0.25 * span:
        return len(inner), 0.0
    inner = [(a, c) for a, c in inner if max(abs(gain * a), abs(c)) > 0.05 * span]
    return len(inner), sum(abs(gain * a - c) <= SAME * span for a, c in inner) / len(inner) if inner else 0.0


def _varying(stick, cmds) -> tuple[list[int], list[int]]:
    """axes and command numbers that take more than one value; the rest cannot tell anything"""
    a0, c0 = stick[0][1], cmds[0][1]
    return [k for k in range(len(a0)) if any(a[k] != a0[k] for _, a in stick)], [k for k in range(6) if any(c[k] != c0[k] for _, c in cmds)]


def _by_function(stick, times, cmds) -> tuple[float, float] | None:
    best = None
    axes, comps = _varying(stick, cmds)
    for ax in axes:
        for comp in comps:
            n, share = _line(stick, times, cmds, ax, comp, 0)
            if n >= MIN_INNER and share >= LINE_SHARE:
                moved = max(_line(stick, times, cmds, ax, comp, s)[1] for s in SHIFTS)
                if share - moved >= LINE_LIFT and (best is None or share - moved > best[0] - best[1]):
                    best = (share, moved)
            n, share = _function(stick, times, cmds, ax, comp, 0)
            delay = 0
            if n >= MIN_INNER and SAME * 5 < share < FUNCTION_SHARE:
                share, back, n = max((v, -d, k) for d in DELAYS for k, v in [_function(stick, times, cmds, ax, comp, d)] if k >= MIN_INNER)
                delay = -back
            if n < MIN_INNER or share < FUNCTION_SHARE:
                continue
            moved = max(_function(stick, times, cmds, ax, comp, delay + s)[1] for s in SHIFTS)
            if share - moved >= FUNCTION_LIFT and (best is None or share - moved > best[0] - best[1]):
                best = (share, moved)
    return best


def fed_topics(stick, tr: Trace) -> dict[str, tuple[float, float]]:
    """command topic -> (share, share with the stick moved in time), for the topics this joystick feeds"""
    out = {}
    if len(stick) < MIN_INNER or len({len(a) for _, a in stick}) != 1 or len({a for _, a in stick[:200000]}) < 5:
        return out
    times = [t for t, _ in stick]
    for topic, cmds in sorted(tr.all.items()):
        if not any(abs(x) > MOVES for _, c in cmds for x in c):
            continue
        f = _by_function(stick, times, cmds)
        if f:
            out[topic] = f
    return out


def _pure(stick, times, cmds) -> bool:
    """A topic that only this stick feeds is still when the stick is still. The motor topic often is not: a planner uses it too."""
    n = off = 0
    for t, c in cmds:
        if any(abs(x) > MOVES for x in c):
            n += 1
            off += _off_rest(stick, times, t) is not None
    return n > 0 and off / n >= PURE


def _off_rest(stick, times, t: int):
    """The stick's axes at t if one of the driving axes was pushed then or up to 0.3 s before, else None."""
    i = bisect.bisect_right(times, t) - 1
    if i < 0 or t - times[i] > STICK_OLD_NS:
        return None
    j = i
    while j >= 0 and (j == i or t - times[j] <= 300_000_000):
        if any(abs(x) > REST and abs(x) < 0.999 or abs(x) >= 0.999 and k < 2 for k, x in enumerate(stick[j][1])):
            return stick[i][1]
        j -= 1
    return None


def _lines(stick, times, cmds) -> dict[int, tuple[int, float]]:
    """command number -> (axis, gain), where command = gain x stick holds for this topic"""
    lines: dict[int, tuple[float, int, float]] = {}
    axes, comps = _varying(stick, cmds)
    for ax in axes:
        for comp in comps:
            n, share = _line(stick, times, cmds, ax, comp, 0)
            if n >= MIN_INNER and share >= LINE_SHARE and (comp not in lines or share > lines[comp][0]):
                if share - max(_line(stick, times, cmds, ax, comp, x)[1] for x in SHIFTS) >= LINE_LIFT:
                    lines[comp] = (share, ax, _gain(stick, times, cmds, ax, comp))
    return {comp: (ax, g) for comp, (_, ax, g) in lines.items()}


def _on_line(stick, times, cmds, lines) -> list[tuple[int, tuple]]:
    """Commands that are this stick's: every number the stick drives is gain x stick at that moment, and the stick was pushed."""
    if not lines or not cmds:
        return []
    span = {comp: max(abs(c[comp]) for _, c in cmds) for comp in lines}
    out = []
    for t, c in cmds:
        i = bisect.bisect_right(times, t) - 1
        if i < 0 or t - times[i] > STICK_OLD_NS or not any(abs(x) > MOVES for x in c):
            continue
        a = stick[i][1]
        if any(abs(a[ax]) > REST for ax, _ in lines.values()) and all(abs(g * a[ax] - c[comp]) <= 2 * SAME * span[comp] for comp, (ax, g) in lines.items()):
            out.append((t, c))
    return out


def _gain(stick, times, cmds, ax: int, comp: int) -> float:
    top = max(abs(a[ax]) for _, a in stick)
    g = []
    for t, c in cmds:
        i = bisect.bisect_right(times, t) - 1
        if i >= 0 and t - times[i] <= STICK_OLD_NS and 0.04 * top < abs(stick[i][1][ax]) < 0.97 * top:
            g.append(c[comp] / stick[i][1][ax])
    return sorted(g)[len(g) // 2] if g else 0.0


def fed(stick, tr: Trace, spans) -> tuple[str, float, float, list[tuple[int, int, int]]] | None:
    """(topic, share, share when moved in time, stretches in `spans`) for the topic this joystick feeds, or None"""
    if not stick or stick[-1][0] - stick[0][0] <= 1.5 * PIECE_NS:
        return _fed_piece(stick, tr, spans)
    width = len(stick[0][1])
    pieces, a, end = [], stick[0][0], stick[-1][0]
    while a < end:
        b = end + STICK_OLD_NS if end - a <= 1.5 * PIECE_NS else a + PIECE_NS
        part = Trace(tr.sink, {k: v for k, h in tr.hits.items() if (v := _cut(h, a, b))}, [], {k: v for k, h in tr.all.items() if (v := _cut(h, a, b))})
        st = _cut(stick, a, b)
        inside = [(max(x, a), min(y, b - 1)) for x, y in spans if x < b and y > a]
        if st and inside:
            pieces.append((st, part, inside, _fed_piece(st, part, inside)))
        a = b
    found: dict[str, list] = {}
    for x in pieces:
        if x[3]:
            found.setdefault(x[3][0], []).append(x)
    if not found:
        return None
    topic = max(found, key=lambda k: (sum(n for x in found[k] for *_, n in x[3][3]), k))
    lines = []  # what one piece taught explains a lone tap in another
    for st, part, _, _ in found[topic]:
        x = _lines(st, [t for t, _ in st], part.all[topic])
        if x and x not in lines:
            lines.append(x)
    cuts = []
    for st, part, inside, f in pieces:
        if f and f[0] == topic:
            cuts += f[3]
        elif topic in part.all and all(len(a) == width for _, a in st):
            times = [t for t, _ in st]
            best = sorted({c for x in lines for c in _on_line(st, times, part.all[topic], x)})  # a setting may change within a piece
            moving = sum(any(abs(v) > MOVES for v in c) for _, c in part.all[topic])
            if best and len(best) >= LINE_SHARE * moving:
                relayed = topic != tr.sink and tr.hits.get(topic)  # then only what reached the motors counts
                cuts += fed_stretches(part, topic, inside, part.hits.get(topic, []) if relayed else best, different=1)
    shares = [x[3] for x in found[topic]]
    return topic, min(x[1] for x in shares), max(x[2] for x in shares), sorted(cuts)


def _cut(items, a: int, b: int) -> list:
    return items[bisect.bisect_left(items, a, key=lambda x: x[0]) : bisect.bisect_left(items, b, key=lambda x: x[0])]


def _fed_piece(stick, tr: Trace, spans) -> tuple[str, float, float, list[tuple[int, int, int]]] | None:
    """fed() for one piece of the log: the topic this joystick feeds most purely. One topic
    only: further down the line the planner's commands may be mixed in, and those must not be counted as the stick's."""
    rows = fed_topics(stick, tr)
    if not rows:
        return None
    times = [t for t, _ in stick]
    pure = [t for t in rows if _pure(stick, times, tr.all[t])]
    if pure:
        top = max(rows[t][0] for t in pure)
        topic = min((t for t in pure if rows[t][0] >= top - 0.05), key=lambda t: (t == tr.sink, len(tr.all[t]), t))  # nearest the stick: not the motor topic, fewest commands
        cuts = fed_stretches(tr, topic, spans)
    else:  # only a topic that somebody else uses as well: count nothing but the commands that are this stick's
        topic = max(rows, key=lambda t: (rows[t][0], t))
        cuts = fed_stretches(tr, topic, spans, _on_line(stick, times, tr.all[topic], _lines(stick, times, tr.all[topic])))
    return (topic, *rows[topic], cuts) if cuts else None


def fed_stretches(tr: Trace, topic: str, spans, only=None, different: int = MIN_MOVING) -> list[tuple[int, int, int]]:
    """(start, end, commands) inside `spans` where moving commands of this topic reached the motors. A topic the motor
    topic repeats elsewhere in the log counts only where it is repeated: a stick touched while the robot ignores it is not driving."""
    hits = tr.hits.get(topic)
    use = hits if hits and topic != tr.sink else [(t, c) for t, c in tr.all.get(topic, []) if any(abs(x) > MOVES for x in c)]
    use = [(t, c) for t, c in (use if only is None else only) if any(a <= t <= b for a, b in spans)]
    if len({c for _, c in use}) < different:
        return []
    runs: list[list[int]] = []
    for t, _ in use:
        if runs and t - runs[-1][1] <= TAP_GAP_NS:
            runs[-1][1], runs[-1][2] = t, runs[-1][2] + 1
        else:
            runs.append([t, t, 1])
    return [(a, b, n) for a, b, n in runs if n >= MIN_TAP]
