"""Follow the commands, not the names: which topic's messages actually reached the motors, and when.

The robot's final command topic repeats what one of its inputs sent a moment earlier. While the control reports
say a human is driving, the input being repeated is the human's, whatever the topic is called. If that same input
is repeated again while the reports say no human is driving, the reports do not match the robot's own commands.

What this cannot see: an input that was never recorded, commands reshaped on the way (smoothed, blended, scaled by
more than the tolerance), a human who shares one topic with the autonomy, and a human in a log whose reports never
once say "human" (there is then nothing to learn the human's input from).
"""
from __future__ import annotations

import bisect
import json
from dataclasses import dataclass, field

NS = 1_000_000_000
LAG_NS = 3 * NS // 10  # a forwarded command follows its input within this time
JITTER_NS = NS // 50  # the bag may stamp the output slightly before the input
EDGE_NS = NS // 2  # ignore this much on each side of a reported change: reports and commands do not switch at the same instant
REL_TOL, ABS_TOL = 0.01, 1e-3
MIN_COMMANDS = 5
MAX_BYTES = 4096

COMMAND_TYPES = {"Twist", "TwistStamped", "AckermannDrive", "AckermannDriveStamped"}
INPUT_TYPES = COMMAND_TYPES | {"Joy"}


def may_be_command(encoding: str, schema_name: str | None, data: bytes) -> bool:
    """Cheap test while reading: keep these bytes, a motion command or joystick state may be inside. By type or shape, never by topic name."""
    if len(data) > MAX_BYTES:
        return False
    if encoding == "json":
        return (b'"linear"' in data and b'"angular"' in data) or b'"steering_angle"' in data or b'"axes"' in data
    return bool(schema_name) and schema_name.rsplit("/", 1)[-1] in INPUT_TYPES


def content_key(m) -> str:
    """What a message says, without when it was said. An untouched joystick sends the same state with a new header stamp
    many times a second; that is one state, not many commands. Falls back to the byte hash when the content was not kept."""
    body = m.body() if m.data is not None else None
    if not isinstance(body, dict) or not body:  # {}: the file gives no fields for it, and then every command would look the same
        return m.hash
    return json.dumps({k: v for k, v in body.items() if k not in ("header", "stamp")}, sort_keys=True, default=str)


def _numbers(o) -> tuple[float, ...]:
    if isinstance(o, dict):
        return tuple(x for k in sorted(o) for x in _numbers(o[k]))
    if isinstance(o, (int, float)) and not isinstance(o, bool):
        return (float(o),)
    return ()


MOST = 1e12  # no robot is that fast. A log may hold any number, and the square of a larger one stops the arithmetic


def command_vector(body) -> tuple[float, ...] | None:
    """The numbers of a motion command without its timestamp, or None if the message is something else (odometry, for one)."""
    if not isinstance(body, dict):
        return None
    b = {k: v for k, v in body.items() if k not in ("header", "stamp")}
    for wrapper in ("twist", "drive"):
        if set(b) == {wrapper} and isinstance(b[wrapper], dict):
            b = b[wrapper]
    if set(b) == {"linear", "angular"} or "steering_angle" in b:
        v = _numbers(b)
        if not v or not all(x == x and abs(x) != float("inf") for x in v):
            return None
        return v if max(map(abs, v)) < MOST else tuple(max(-MOST, min(MOST, x)) for x in v)
    return None


@dataclass
class Trace:
    sink: str | None = None
    # per input topic: (time of the output command, value), only commands that move the robot
    hits: dict[str, list[tuple[int, tuple[float, ...]]]] = field(default_factory=dict)
    moving: list[int] = field(default_factory=list)  # times of the output's commands that move the robot
    all: dict[str, list[tuple[int, tuple[float, ...]]]] = field(default_factory=dict)  # every six-number command per topic, standing still included
    told: frozenset = frozenset()  # the motors' topics, when somebody who knows the robot named them


def _close(a, b) -> bool:
    for x, y in zip(a, b):
        d = abs(x - y)
        if d > ABS_TOL and d > ABS_TOL + REL_TOL * max(abs(x), abs(y)):  # the first test is only quicker
            return False
    return True


def _matches(src, dst):
    """dst commands that repeat a src command sent just before."""
    times = [t for t, _ in src]
    sums = [sum(v) for _, v in src]
    most = REL_TOL * max((sum(map(abs, v)) for _, v in src), default=0.0) + 1e-9
    window: list[tuple[float, int]] = []  # (sum, index) of the src commands sent just before, by sum: only those with nearly the same sum can be close
    lo = hi = 0
    out = []
    for t, v in dst:
        i, j = bisect.bisect_left(times, t - LAG_NS), bisect.bisect_right(times, t + JITTER_NS)
        for k in range(max(hi, i), j):
            bisect.insort(window, (sums[k], k))
        for k in range(lo, min(i, hi)):
            del window[bisect.bisect_left(window, (sums[k], k))]
        lo, hi = i, max(hi, j)
        s = sum(v)
        room = len(v) * ABS_TOL + REL_TOL * sum(map(abs, v)) + most
        a, b = bisect.bisect_left(window, (s - room, -1)), bisect.bisect_right(window, (s + room, len(src)))
        if any(_close(v, src[k][1]) for _, k in window[a:b]):
            out.append((t, v))
    return out


def trace_commands(messages, time_of, skip) -> Trace:
    vectors: dict[str, list] = {}
    for m in messages:
        if m.data is None or m.topic.startswith("/quaill/") or not may_be_command(m.encoding, m.schema_name, m.data) or skip(m):
            continue
        v = command_vector(m.body())
        if v is not None:
            vectors.setdefault(m.topic, []).append((time_of(m), v))
    return trace_vectors(vectors)


def trace_vectors(vectors: dict[str, list]) -> Trace:
    """the same for commands already read: topic -> [(time, numbers)]"""
    every = {k: x for k, v in vectors.items() if (x := sorted(c for c in v if len(c[1]) == 6))}
    topics = {k: x for k, v in vectors.items() if (x := sorted(c for c in v if any(abs(n) > ABS_TOL for n in c[1])))}
    if len(topics) < 2:
        return Trace(all=every)
    pair = {}
    for d, dst in topics.items():
        for s, src in topics.items():
            if s != d and len(src[0][1]) == len(dst[0][1]):
                pair[s, d] = _matches(src, dst)
    # The end of the line is the topic that repeats the others most.
    explained = {d: len({t for (s, dd), h in pair.items() if dd == d for t, _ in h}) for d in topics}
    sink = max(sorted(topics), key=lambda d: (explained[d], len(topics[d])))
    if not explained[sink]:
        return Trace(all=every)
    return Trace(sink, {s: h for (s, d), h in pair.items() if d == sink and h}, [t for t, _ in topics[sink]], every)


def with_motors(tr: Trace, motors) -> Trace:
    """the same commands, with the motors' topic named by somebody instead of guessed. Of several named, the busiest is the one followed"""
    moves = {t: x for t, v in tr.all.items() if (x := [c for c in v if any(abs(n) > ABS_TOL for n in c[1])])}
    here = sorted(set(motors) & set(moves))
    if not here:
        return tr
    sink = max(here, key=lambda t: len(moves[t]))
    hits = {s: h for s, src in moves.items() if s != sink and (h := _matches(src, moves[sink]))}
    return Trace(sink, hits, [t for t, _ in moves[sink]], tr.all, frozenset(here))


def _inside(items, spans, key=lambda x: x):
    out = []
    ts = [key(x) for x in items]
    for a, b in spans:
        out += items[bisect.bisect_left(ts, a + EDGE_NS) : bisect.bisect_left(ts, b - EDGE_NS)]
    return out


def learn_sources(tr: Trace, human: list[tuple[int, int]], other: list[tuple[int, int]]) -> tuple[list[str], list[str], bool]:
    """(topics that carry the human's commands, topics that carry everyone's, could anything be learned at all)."""
    h_all, o_all = _inside(tr.moving, human), _inside(tr.moving, other)
    if len(h_all) < MIN_COMMANDS:
        return [], [], False
    mine, shared = [], []
    for s, hits in sorted(tr.hits.items()):
        h, o = _inside(hits, human, lambda x: x[0]), _inside(hits, other, lambda x: x[0])
        if len(h) < 0.5 * len(h_all):
            continue
        (shared if o_all and len(o) >= 0.5 * len(o_all) else mine).append(s)
    return mine, shared, bool(mine or shared)


def moving_runs(tr: Trace) -> list[tuple[int, int]]:
    """When commands were moving the robot, pauses under a second included. Empty when the log doesn't say which topic
    is the motors': several command topics and none of them repeats another."""
    live = {k: [t for t, c in v if any(abs(x) > ABS_TOL for x in c)] for k, v in tr.all.items()}
    live = {k: v for k, v in live.items() if v}
    if tr.sink:
        return _runs(tr.moving, NS)
    return _runs(next(iter(live.values())), NS) if len(live) == 1 else []


SWITCH_NS = 5 * NS  # the motors must run this long on something else before a topic counts as one source among several


def _runs(times, gap: int) -> list[tuple[int, int]]:
    out: list[list[int]] = []
    for t in times:
        if out and t - out[-1][1] <= gap:
            out[-1][1] = t
        else:
            out.append([t, t])
    return [(a, b) for a, b in out]


def switching(tr: Trace, topic: str, human, other) -> list[tuple[int, int]]:
    """Stretches of `other` in which the motors followed `topic`, if it is one source among several.

    A pipe that carries everybody's commands explains all of the motors' commands. An input explains them only while it
    is the one in use: somewhere in `other` the motors ran on something else. Empty when the topic is such a pipe, or
    when it only passed on a recorded topic that was not in use while the human drove (then it is known who that was).
    """
    hits = _inside(tr.hits[topic], other, lambda x: x[0])
    mine = {t for t, _ in hits}
    rest = [t for t in _inside(tr.moving, other) if t not in mine]
    if not any(b - a >= SWITCH_NS and not any(a < t < b for t in mine) for a, b in _runs(rest, NS)):
        return []
    sent = [(t, v) for t, v in _inside(tr.all.get(topic, []), other, lambda x: x[0]) if any(abs(x) > ABS_TOL for x in v)]
    for x, msgs in tr.all.items():
        if x in (topic, tr.sink) or not sent:
            continue
        before = _inside(tr.hits.get(x, []), human, lambda h: h[0])
        if len(before) < MIN_COMMANDS and len(_matches(msgs, sent)) >= 0.5 * len(sent):
            return []
    return [(a, b) for a, b in _runs(sorted(mine), NS) if b - a >= NS and len({v for t, v in hits if a <= t <= b}) >= 3]


# ------------------------------------------------------------------ commands reshaped on the way to the motors ------------------------------------------------------------------
# A smoother, a speed limit or a scale factor changes every number, so nothing is repeated exactly. What survives is the
# shape: the output is a delayed, filtered, scaled copy of the input. The delay, filter and scale are learned while a
# human is reported in control and must then reproduce the output in another stretch. Weaker evidence than exact
# repetition, so it is a warning.
GRID_NS = NS // 10
LAGS = range(0, 11)  # grid steps: 0 to 1 s
FILTERS = (0.0, 0.2, 0.5, 1.0)  # seconds
FIT_LEARN, FIT_FOUND = 0.9, 0.8
FIT_WINDOW = 50  # grid steps: 5 s
LEARN_MAX = 3000  # grid steps: 5 min are plenty
MIN_SPREAD = (0.03, 0.05)  # m/s, rad/s: a steady drive has no shape to compare


@dataclass
class Shape:
    lag: int
    filt: float
    gain: tuple[float, float]
    fit: float


def series(items, a: int, n: int) -> list[tuple[float, float] | None]:
    """(forward, turn) held on a 10 Hz grid from a; None where the topic has been silent for half a second."""
    out, i, last = [], bisect.bisect_right(items, (a, (float("inf"),))) - 1, None
    for k in range(n):
        t = a + k * GRID_NS
        while i + 1 < len(items) and items[i + 1][0] <= t:
            i += 1
        last = items[i] if i >= 0 else None
        out.append((last[1][3], last[1][2]) if last and t - last[0] <= NS // 2 else None)
    return out


def _filtered(src, filt: float):
    if not filt:
        return [x or (0.0, 0.0) for x in src]
    a, v, w, out = 0.1 / (filt + 0.1), 0.0, 0.0, []
    for x in src:
        x = x or (0.0, 0.0)
        v, w = v + a * (x[0] - v), w + a * (x[1] - w)
        out.append((v, w))
    return out


def _fit(pairs, gain=None):
    """How much of the output's variation the scaled input reproduces (1 = all), and the scale. None: too steady to tell."""
    n = len(pairs)
    sse = sst = 0.0
    gains = []
    used = False
    for c in (0, 1):
        my = sum(y[c] for _, y in pairs) / n
        var = sum((y[c] - my) ** 2 for _, y in pairs)
        g = gain[c] if gain else 0.0
        if not gain:
            xx = sum(x[c] * x[c] for x, _ in pairs)
            g = sum(x[c] * y[c] for x, y in pairs) / xx if xx > 1e-9 else 0.0
        gains.append(g)
        if (var / n) ** 0.5 < MIN_SPREAD[c]:
            continue
        used = True
        s = MIN_SPREAD[c] ** 2  # both components in units of what counts as movement
        sse += sum((y[c] - g * x[c]) ** 2 for x, y in pairs) / s
        sst += var / s
    return (1 - sse / sst if used else None), (gains[0], gains[1])


def learn_shape(src, dst, human) -> Shape | None:
    best = None
    left = LEARN_MAX
    parts = []
    for a, b in human:
        n = min(left, max(0, (b - a - 2 * EDGE_NS) // GRID_NS))
        if n >= FIT_WINDOW:
            parts.append((series(src, a + EDGE_NS, n), series(dst, a + EDGE_NS, n)))
            left -= n
    if not parts:
        return None
    for filt in FILTERS:
        fs = [(_filtered(s, filt), s, d) for s, d in parts]
        for lag in LAGS:
            pairs = [(f[k - lag], d[k]) for f, s, d in fs for k in range(max(lag, 15), len(d)) if d[k] is not None and s[k - lag] is not None]
            if len(pairs) < 2 * FIT_WINDOW:
                continue
            fit, gain = _fit(pairs)
            if fit is not None and fit >= FIT_LEARN and (best is None or fit > best.fit + 1e-6):
                best = Shape(lag, filt, gain, fit)
    return best


def find_shape(shape: Shape, src, dst, a: int, b: int) -> list[tuple[int, int]]:
    """stretches between a and b where the output is again that filtered, scaled copy of the input"""
    n = max(0, (b - a - 2 * EDGE_NS) // GRID_NS)
    s, d = series(src, a + EDGE_NS, n), series(dst, a + EDGE_NS, n)
    f = _filtered(s, shape.filt)
    out: list[list[int]] = []
    for k in range(FIT_WINDOW, n, 5):
        idx = [i for i in range(k - FIT_WINDOW, k) if i >= shape.lag and d[i] is not None and s[i - shape.lag] is not None]
        if len(idx) < 0.9 * FIT_WINDOW:
            continue
        fit, _ = _fit([(f[i - shape.lag], d[i]) for i in idx], shape.gain)
        if fit is not None and fit >= FIT_FOUND:
            t0, t1 = a + EDGE_NS + (k - FIT_WINDOW) * GRID_NS, a + EDGE_NS + k * GRID_NS
            if out and t0 <= out[-1][1]:
                out[-1][1] = t1
            else:
                out.append([t0, t1])
    return [(x, y) for x, y in out]
