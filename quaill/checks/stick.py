"""Did the wheels follow a joystick? By message type (sensor_msgs/Joy), never by topic name.

A joystick message comes from a device in somebody's hand, whatever its topic is called. If the motor commands are a
scaled, slightly delayed copy of the same stick axis, again and again, that stick was driving. Nobody has to say first
when a human drove, so this also works on a log that calls itself autonomous from start to end.

One 5 s window can match by chance. So the axis, the delay and the scale are chosen once for the whole log, and that
one choice must explain 10 s without a break. It stays a warning: software can publish joystick messages too, and
an operator who mirrors the robot on a stick that is not forwarded, staying a few tenths of a second AHEAD of it,
looks the same (one who trails it is told apart: the stick then fits the motors better shifted the other way). A stick moved on its own and not forwarded does not match. Not seen: a stick that was not recorded,
commands mixed with others, driving in bursts shorter than about 10 s.
"""
from __future__ import annotations

import bisect
from collections import Counter

from .trace import EDGE_NS, GRID_NS, MIN_SPREAD, Trace

WINDOW = 50  # grid steps: 5 s
STEP = 25
LAGS = range(0, 8)  # grid steps: 0 to 0.7 s
MAX_VOTERS = 400  # windows used to choose the axis, spread over the log
MIN_AXIS = 0.08  # the stick must really move
R_VOTE, FIT = 0.9, 0.8
RUN = 3  # windows in a row, 2.5 s apart: 10 s of following without a break


def _held(items, a: int, n: int):
    """value held on a 10 Hz grid; None where the topic has been silent for half a second"""
    out, times = [], [t for t, _ in items]
    i = bisect.bisect_right(times, a) - 1
    for k in range(n):
        t = a + k * GRID_NS
        while i + 1 < len(items) and times[i + 1] <= t:
            i += 1
        out.append(items[i][1] if i >= 0 and t - times[i] <= 5 * GRID_NS else None)
    return out


def _spread(x) -> float:
    m = sum(x) / len(x)
    return (sum((v - m) ** 2 for v in x) / len(x)) ** 0.5


def _line(x, y) -> tuple[float, float]:
    """(correlation, scale) of y against x"""
    mx, my = sum(x) / len(x), sum(y) / len(y)
    xx, yy = sum((v - mx) ** 2 for v in x), sum((v - my) ** 2 for v in y)
    xy = sum((a - mx) * (b - my) for a, b in zip(x, y))
    return (xy / (xx * yy) ** 0.5, xy / xx) if xx > 1e-12 and yy > 1e-12 else (0.0, 0.0)


def _axes(m) -> tuple[float, ...] | None:
    b = m.body()
    ax = b.get("axes") if isinstance(b, dict) else None
    if not isinstance(ax, (list, tuple)) or not 0 < len(ax) <= 32 or not all(isinstance(v, (int, float)) and abs(v) < 1e6 for v in ax):
        return None
    return tuple(float(v) for v in ax)


def stick_topics(messages, time_of, skip) -> dict[str, list]:
    out: dict[str, list] = {}
    for m in messages:
        if m.data is None or m.topic.startswith("/quaill/") or (m.schema_name or "").rsplit("/", 1)[-1] != "Joy" or skip(m):
            continue
        ax = _axes(m)
        if ax is not None:
            out.setdefault(m.topic, []).append((time_of(m), ax))
    for v in out.values():
        v.sort()
    return out


def follow_stick(stick, tr: Trace, spans) -> tuple[str, list[tuple[int, int]]] | None:
    """(motor topic, stretches of `spans` in which it followed the stick), or None."""
    if not tr.all:
        return None
    motor = tr.sink if tr.sink in tr.all else max(sorted(tr.all), key=lambda t: len(tr.all[t]))
    parts = []
    for a, b in spans:
        a, n = a + EDGE_NS, max(0, (b - a - 2 * EDGE_NS) // GRID_NS)
        if n >= WINDOW + LAGS[-1]:
            parts.append((a, n, _held(stick, a, n), _held(tr.all[motor], a, n)))
    windows = []  # (part, end index) where both the stick and the motors are present and move
    for p, (a, n, s, d) in enumerate(parts):
        for k in range(WINDOW + LAGS[-1], n + 1, STEP):
            w, v = s[k - WINDOW - LAGS[-1] : k], d[k - WINDOW : k]
            if None in w or None in v or len({len(x) for x in w}) != 1 or len(set(w)) < 5 or len(set(v)) < 5:
                continue
            windows.append((p, k))
    best = None
    for comp, spread in ((3, MIN_SPREAD[0]), (2, MIN_SPREAD[1])):  # forward, turn
        votes: Counter = Counter()
        gains: dict = {}
        for p, k in windows[:: max(1, len(windows) // MAX_VOTERS)]:
            _, _, s, d = parts[p]
            y = [x[comp] for x in d[k - WINDOW : k]]
            if _spread(y) < spread:
                continue
            top = None
            for ax in range(len(s[k - 1])):
                if _spread([x[ax] for x in s[k - WINDOW : k]]) < MIN_AXIS:
                    continue
                for lag in LAGS:
                    r, g = _line([x[ax] for x in s[k - WINDOW - lag : k - lag]], y)
                    if abs(r) >= R_VOTE and (top is None or abs(r) > top[0]):
                        top = (abs(r), ax, lag, g)
            if top:
                votes[top[1]] += 1
                gains.setdefault(top[1], []).append((top[3], top[2]))
        if not votes:
            continue
        ax = votes.most_common(1)[0][0]
        gs, ls = sorted(g for g, _ in gains[ax]), sorted(x for _, x in gains[ax])
        gain, lag = gs[len(gs) // 2], ls[len(ls) // 2]
        found: list[list[int]] = []
        run, best_run, last = 0, 0, None
        for p, k in windows:
            a, _, s, d = parts[p]
            y = [x[comp] for x in d[k - WINDOW : k]]
            if len(s[k - 1]) <= ax or _spread(y) < spread:
                continue
            my = sum(y) / WINDOW
            fit = 0.0
            for near in range(max(0, lag - 1), min(LAGS[-1], lag + 1) + 1):  # the grid is coarse: the delay may fall on either side
                x = [v[ax] * gain for v in s[k - WINDOW - near : k - near]]
                off = 0.0  # a centred stick means zero: no free offset
                if _spread(x) >= 0.5 * spread:
                    fit = max(fit, 1 - sum((q - v - off) ** 2 for q, v in zip(y, x)) / sum((q - my) ** 2 for q in y))
            back = 0.0  # the stick shifted the other way: a person copying the robot fits that at least as well
            for m in range(1, LAGS[-1] + 1):
                if k + m > len(s) or None in s[k - WINDOW + m : k + m]:
                    break
                x = [v[ax] * gain for v in s[k - WINDOW + m : k + m]]
                back = max(back, 1 - sum((q - v) ** 2 for q, v in zip(y, x)) / sum((q - my) ** 2 for q in y))
            if fit < FIT or back >= fit - 0.02:
                continue
            t0, t1 = a + (k - WINDOW) * GRID_NS, a + (k - 1) * GRID_NS
            if last == (p, k - STEP):
                run += 1
                found[-1][1], found[-1][2] = t1, run
            else:
                run = 1
                found.append([t0, t1, 1])  # windows in a row only: a lone chance window never widens a stretch
            best_run, last = max(best_run, run), (p, k)
        if best_run >= RUN and (best is None or best_run > best[0]):
            best = (best_run, [(x, y) for x, y, n in found if n >= RUN])
    return (motor, best[1]) if best else None
