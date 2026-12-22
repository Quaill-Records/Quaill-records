"""Did the wheels follow a joystick? By message type (sensor_msgs/Joy), never by topic name.

A joystick message comes from a device in somebody's hand, whatever its topic is called. If the motor commands are a
scaled copy of the same stick axis, delayed by up to 1.2 s, again and again, that stick was driving. Nobody has to say first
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

from .trace import EDGE_NS, GRID_NS, MIN_SPREAD, Trace, _close

WINDOW = 50  # grid steps: 5 s
STEP = 25
LAGS = range(0, 13)  # grid steps: 0 to 1.2 s (a remote operator over the internet is often 1 s behind)
MAX_VOTERS = 400  # windows used to choose the axis, spread over the log
MIN_AXIS = 0.08  # the stick must really move
R_VOTE, FIT = 0.9, 0.8
DIRECTION_MARGIN = 0.002  # correlation: the stick must match better earlier than later by at least this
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
            # the same question at any scale: is the stick a better match shifted later (a person copying) than earlier?
            ahead = max(abs(_line([v[ax] for v in s[k - WINDOW - m : k - m]], y)[0]) for m in LAGS)
            later = max((abs(_line([v[ax] for v in s[k - WINDOW + m : k + m]], y)[0]) for m in range(1, LAGS[-1] + 1)
                         if k + m <= len(s) and None not in s[k - WINDOW + m : k + m]), default=0.0)
            if later >= ahead - DIRECTION_MARGIN:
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


# ------------------------------------------------------------------ did the stick CAUSE the commands? ------------------------------------------------------------------
# A stick that is hooked up makes the commands: a teleop node sends a new command the moment a joystick message
# arrives, so command changes land within a millisecond or two of a stick message. While the stick moves, a joystick
# driver sends a message every few milliseconds, so "soon after a stick message" alone proves nothing: somebody
# copying the robot moves the stick exactly when the commands change. The test is finer: moved by 3-12 ms (still
# inside the same burst), do the changes still sit within 2 ms of a stick message sent off the driver's steady beat?
# On two real runs: 76-95% as recorded, 27-32% when moved. A copier's commands come from the robot's own clock and sit at the moved level.
# Used only to word the finding: a teleop node that sends on its own timer shows no timing either, and still drove.
CAUSE_NS = 2_000_000
MIN_CHANGES = 20
SHIFTS = [s * 1_000_000 for s in range(-12, 13) if abs(s) >= 3]  # fixed, so the same file always gives the same answer


REPLY_FLOOR_NS = 100_000  # a reply needs at least 0.1 ms: closer than that is the recorder stamping a batch
RELAY_NS = 300_000_000  # a command whose value was on another command topic this recently was relayed, not made here


def _moving(stick) -> list[int]:
    """times of stick messages whose axes differ from the message before: the stick moved. A repeat of the same state
    (an idle beat, whatever its rate or steadiness) cannot make a command change, and a robot clock that happens to
    tick just behind such repeats is not mistaken for the stick."""
    return [t for (_, a), (t, b) in zip(stick, stick[1:]) if a != b]


def _after(ticks: list[int], times: list[int]) -> float:
    k = 0
    for t in times:
        j = bisect.bisect_right(ticks, t - REPLY_FLOOR_NS) - 1
        k += j >= 0 and t - ticks[j] <= CAUSE_NS
    return k / len(times)


def stick_timing(stick, tr: Trace, spans) -> tuple[str | None, str, float, float]:
    """("caused" | "not shown" | None, topic, share of command changes within 2 ms after a stick message, share when moved).

    "caused": on some command topic, changes sit right behind stick messages far more often than when moved a little.
    "not shown": some command topic changes often enough to tell, and none does. None: too little to tell.
    """
    ticks = _moving(stick)
    rows = []
    for topic, msgs in sorted(tr.all.items()):
        changes, last = [], None
        for t, v in msgs:
            if last is not None and v != last and any(abs(x) > 1e-3 for x in v) and any(a <= t <= b for a, b in spans):
                changes.append(t)
            last = v
        if len(changes) < MIN_CHANGES:
            continue
        share = _after(ticks, changes)
        chance = sum(_after(ticks, [t + s for t in changes]) for s in SHIFTS) / len(SHIFTS)
        rows.append((share - chance, topic, share, chance))
    if not rows:
        return (None, "", 0.0, 0.0)
    lift, topic, share, chance = max(rows)
    return ("caused" if share >= 0.6 and lift >= 0.3 else "not shown", topic, share, chance)



LOCAL_NS = 5_000_000_000  # stick driving is judged in 5 s stretches, so a few seconds of it inside a long autonomous drive count
TIMED_SHARE = 0.6
MAX_P = 1e-9  # a stretch is kept only if chance would give that many timed changes less than once in a billion


def _tail(n: int, k: int, p: float) -> float:
    """P(at least k of n) for chance p: how surprising k timed changes are"""
    p = min(max(p, 0.05), 0.95)
    from math import exp, lgamma, log
    return min(1.0, sum(exp(lgamma(n + 1) - lgamma(i + 1) - lgamma(n - i + 1) + i * log(p) + (n - i) * log(1 - p)) for i in range(k, n + 1)))


AGREE = 0.85  # share of timed changes that must move the way the stick moved, on one axis and one command component


def _agrees(stick, ticks, times, steps) -> bool:
    """A stick that made the commands moves them the way it moves: pushed further, command bigger (or, with a negative
    scale, smaller), every time. Real teleop topics agreed 100% on two runs. A node that only re-sends another
    command when a joystick message arrives, or a planner woken by a sensor read on the joystick's thread, is timed
    by the stick but moves at random against it."""
    rows = []
    for t, d in zip(times, steps):
        j = bisect.bisect_right(ticks, t - REPLY_FLOOR_NS) - 1
        if j < 0 or t - ticks[j] > CAUSE_NS:
            continue
        rows.append((ticks[j], d))
    if len(rows) < 10:
        return False
    times_all = [t for t, _ in stick]
    pairs = []
    for tk, d in rows:
        i = bisect.bisect_left(times_all, tk)
        if 0 < i < len(stick) and times_all[i] == tk:
            pairs.append((tuple(x - y for x, y in zip(stick[i][1], stick[i - 1][1])), d))
    sg = lambda x: (x > 1e-9) - (x < -1e-9)
    for ax in range(len(pairs[0][0]) if pairs else 0):
        for c in range(len(pairs[0][1])):
            both = [(sg(ds[ax]), sg(ds[ax]) * sg(dc[c])) for ds, dc in pairs if ax < len(ds) and sg(ds[ax]) and sg(dc[c])]
            pr = [x for _, x in both]
            ways = sum(d > 0 for d, _ in both), sum(d < 0 for d, _ in both)  # pushed AND released: one steady push agrees by accident
            if len(pr) >= 20 and min(ways) >= 5 and abs(sum(pr)) >= AGREE * len(pr):
                return True
    return False


def stick_timed(stick, tr: Trace, spans) -> tuple[str, float, float, list[tuple[int, int, int]]] | None:
    """Commands MADE by the stick inside `spans`, found by timing alone (no 10 s shape match needed, so short turns count).

    Each command change is timed if it lands within 2 ms after a stick message. Stretches where most changes in 5 s
    are timed become candidates; one is kept when, compared with the same changes moved by 3-12 ms, chance would give
    that many timed changes less than once in a billion. Returns (command topic, share timed in the kept stretches,
    share when moved, [(start, end, timed changes)]) for the topic with the most timed changes, or None.
    """
    ticks = _moving(stick)
    if not ticks:
        return None

    def timed_at(ts):
        return [(j := bisect.bisect_right(ticks, t - REPLY_FLOOR_NS) - 1) >= 0 and t - ticks[j] <= CAUSE_NS for t in ts]

    best = None
    for topic, msgs in sorted(tr.all.items()):
        others = sorted((t, v) for o, m in tr.all.items() if o != topic for t, v in m)
        ot = [t for t, _ in others]
        changes, steps, last = [], [], None
        for t, v in msgs:
            if last is not None and v != last and any(abs(x) > 1e-3 for x in v) and any(a <= t <= b for a, b in spans):
                j, relayed = bisect.bisect_right(ot, t) - 1, False
                while j >= 0 and t - ot[j] <= RELAY_NS and not relayed:  # e.g. a deadman node re-sending the planner's command on each joystick message
                    relayed = _close(v, others[j][1])
                    j -= 1
                if not relayed:
                    changes.append(t)
                    steps.append(tuple(x - y for x, y in zip(v, last)))
            last = v
        if len(changes) < MIN_CHANGES:
            continue
        hit = timed_at(changes)
        flag = [False] * len(changes)
        lo = 0
        for hi in range(len(changes)):  # every 5 s run of changes ending here
            while changes[hi] - changes[lo] > LOCAL_NS:
                lo += 1
            n = hi - lo + 1
            if n >= 10 and sum(hit[lo : hi + 1]) >= TIMED_SHARE * n:
                for j in range(lo, hi + 1):
                    flag[j] = True
        runs, cur = [], None
        for j, f in enumerate(flag):
            if f and cur is not None and changes[j] - changes[cur[1]] <= 2_000_000_000:
                cur[1] = j
            elif f:
                cur = [j, j]
                runs.append(cur)
            else:
                cur = None if cur is None or changes[j] - changes[cur[1]] > 2_000_000_000 else cur
        kept, k_all, n_all, c_all = [], 0, 0, 0.0
        pool_t: list[int] = []
        pool_d: list = []
        for a, b in runs:
            seg = changes[a : b + 1]
            k = sum(hit[a : b + 1])
            chance = sum(sum(timed_at([t + d for t in seg])) for d in SHIFTS) / (len(SHIFTS) * len(seg))
            if k >= 10 and _tail(len(seg), k, chance) < MAX_P:
                kept.append((seg[0], seg[-1], k))
                k_all, n_all, c_all = k_all + k, n_all + len(seg), c_all + chance * len(seg)
                pool_t += seg
                pool_d += steps[a : b + 1]
        if kept and not _agrees(stick, ticks, pool_t, pool_d):  # judged over all stretches together: luck averages out, a driver agrees every turn
            kept = []
        if kept and (best is None or k_all > best[0]):
            best = (k_all, (topic, k_all / n_all, c_all / n_all, kept))
    return best[1] if best else None
