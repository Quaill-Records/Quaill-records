"""Does the arm follow its commands in every episode the way it does in the others?

An arm that is sent to 40 degrees goes to about 40, a little later. How near and how much later depends on the arm, so it is taken from the
dataset itself. An episode where the whole arm goes only half as far, one joint ends up somewhere else, or the arm follows later was recorded with another scale,
another zero or another delay between the two columns. A model learns from exactly these pairs. Says nothing when the commands aren't positions.
"""
from __future__ import annotations

from statistics import median

LAGS = 16


def _fit(c: list[float], s: list[float]) -> tuple[float, float, float]:
    """(slope, share of the movement explained, how much the arm moved) of s over c"""
    n = len(c)
    mc, ms = sum(c) / n, sum(s) / n
    cc = sum((x - mc) ** 2 for x in c)
    ss = sum((x - ms) ** 2 for x in s)
    cs = sum((x - mc) * (y - ms) for x, y in zip(c, s))
    if not cc or not ss:
        return 0.0, 0.0, 0.0
    return cs / cc, cs * cs / (cc * ss), (ss / n) ** 0.5


def _lag(c: list[float], s: list[float]) -> tuple[int, float, list[float]]:
    """after how many frames the arm is where it was sent, and how well that fits"""
    fits = [_fit(c[: len(c) - k], s[k:])[1] for k in range(min(LAGS, len(c) // 4))]
    k = max(range(len(fits)), key=fits.__getitem__)
    return k, fits[k], fits


def _halves(c: list[float], s: list[float], least: float) -> list[tuple[float, float, float]] | None:
    """(slope, middle of the command, middle of the answer) in each half, or None when the joint rests in one of them"""
    out = []
    for a, b in ((0, len(c) // 2), (len(c) // 2, len(c))):
        x, y = c[a:b], s[a:b]
        g, _, w = _fit(x, y)
        if w < least:
            return None
        out.append((g, sum(x) / len(x), sum(y) / len(y)))
    return out


def _wide(v: list[float], least: float) -> float:
    """how far off the usual still counts as usual"""
    m = median(v)
    return max(least, 8 * median(abs(x - m) for x in v))


def follow(actions, states, episodes) -> dict | None:
    """{"usual_lag", "scale": [[episode, joint, how far it goes compared with the others]], "zero": [[episode, joint, how far beside]],
    "delay": [[episode, frames later than the others]], "joints", "read"}, or None when it can't be told"""
    wide = max(map(len, states), default=0)
    if not wide or len(actions) != len(states) or max(map(len, actions), default=0) != wide:
        return None
    by: dict = {}
    for i, e in enumerate(episodes):
        if len(states[i]) == wide == len(actions[i]):  # a position that wasn't a number is left out
            by.setdefault(e, []).append(i)
    eps = {}
    for e, at in by.items():
        if len(at) >= 60:
            eps[e] = [([float(actions[i][j]) for i in at], [float(states[i][j]) for i in at]) for j in range(wide)]
    if len(eps) < 6:
        return None
    # joints whose command is a place the arm then goes to
    good, spread, lags = [], {}, {}
    half: dict = {}
    first = {e: {j: _lag(*eps[e][j]) for j in range(wide)} for e in list(eps)[:: max(1, len(eps) // 12)][:12]}
    for j in range(wide):
        seen = [_fit(*eps[e][j])[2] for e in first]
        spread[j] = median(seen)
        if spread[j] and median(first[e][j][1] for e in first) > 0.97 and 0.6 < median(_fit(eps[e][j][0][: len(eps[e][j][0]) - first[e][j][0]], eps[e][j][1][first[e][j][0] :])[0] for e in first) < 1.6:
            good.append(j)
            lags[j] = round(median(first[e][j][0] for e in first))
    if not good:
        return None
    slopes, zeros, delays = {j: {} for j in good}, {j: {} for j in good}, {}
    for e, joints in eps.items():
        late = []
        for j in good:
            c, s = joints[j]
            k = lags[j]
            g, r, w = _fit(c[: len(c) - k], s[k:])
            if w < 0.3 * spread[j]:
                continue
            best, fit, fits = _lag(c, s)
            if fit > 0.97:
                late.append((best - k, fit - (fits[k] if k < len(fits) else 0)))
                h = _fit(c[: len(c) - best], s[best:])[0]
                slopes[j][e] = h
            half[e, j] = _halves(c[: len(c) - best], s[best:], 0.2 * spread[j])
            c, s = c[: len(c) - k], s[k:]
            zeros[j][e] = (sum(c) / len(c), sum(s) / len(s))
        if len(late) >= 2:
            delays[e] = (median(x for x, _ in late), median(x for _, x in late))
    out: dict = {"usual_lag": round(median(lags.values())), "scale": [], "zero": [], "delay": [], "joints": good, "read": len(eps)}
    def holds(e, j, off, w) -> bool:
        """an arm that presses on something also stops short of its command, but not all the time: a wrong scale or zero holds alike in both halves"""
        h = half.get((e, j))
        if not h:
            return False
        a, b = map(off, h)
        return a * b > 0 and min(abs(a), abs(b)) > 0.6 * max(w, abs(a), abs(b))

    for j in good:
        if len(slopes[j]) >= 6:
            m = median(slopes[j].values())
            w = _wide(list(slopes[j].values()), 0.12 * m)
            out["scale"] += [[e, j, round(g / m, 3)] for e, g in slopes[j].items() if abs(g - m) > w and (not half.get((e, j)) or holds(e, j, lambda x: x[0] - m, w))]
            off = {e: s - m * c for e, (c, s) in zeros[j].items()}
            if len(off) >= 6:
                o = median(off.values())
                w = _wide(list(off.values()), 0.35 * spread[j])
                odd = {e for e, k, _ in out["scale"] if k == j}
                out["zero"] += [[e, j, round(x - o, 4)] for e, x in off.items() if abs(x - o) > w and e not in odd and holds(e, j, lambda h: h[2] - m * h[1] - o, w)]
    if len(delays) >= 6:
        m = median(k for k, _ in delays.values())
        w = _wide([k for k, _ in delays.values()], 3.5)
        out["delay"] = [[e, round(k - m)] for e, (k, gain) in delays.items() if abs(k - m) > w and gain > 0.002]
    # a load or a tired motor holds one joint back; another scale changes the arm, most joints of it and by the same factor
    whole = []
    for e in {x[0] for x in out["scale"]}:
        moved = [j for j in good if e in slopes[j]]
        by = [x for x in out["scale"] if x[0] == e]
        m = median(x[2] for x in by)
        if len(by) >= max(2, 0.6 * len(moved)) and all(abs(x[2] / m - 1) < 0.1 for x in by):
            whole += by
    out["scale"] = sorted(whole)
    for k in ("scale", "zero", "delay"):  # no majority, no "usual"
        if len({x[0] for x in out[k]}) > 0.25 * len(eps):
            out[k + "_many"], out[k] = len({x[0] for x in out[k]}), []
    return out


def stands_still(actions, states, episodes, fps=0.0) -> dict[int, tuple[int, int]]:
    """{episode: (frame, how many)}: for a second or more every position repeats the one before to the last digit, while at least two commands go
    a good part of the way they ever go. What they do in its last half second doesn't count, because an arm starts later
    than its commands. Only the longest such piece of an episode. One joint alone isn't named: a gripper that holds something does that."""
    if len(actions) != len(states) or not any(states):
        return {}
    ways = []
    for x in zip(*actions[:: max(1, len(actions) // 20000)]):
        x = sorted(x)
        ways.append(x[int(0.99 * (len(x) - 1))] - x[int(0.01 * (len(x) - 1))])
    out, i, least, begins = {}, 0, max(30, round(fps)), 0
    while i < len(states):
        if i and episodes[i] != episodes[i - 1]:
            begins = i
        k = i + 1
        while k < len(states) and states[i] and states[k] == states[i] and episodes[k] == episodes[i]:
            k += 1
        if k - i >= least and k - i > out.get(episodes[i], (0, 0))[1] and sum(w > 0 and max(x) - min(x) > 0.25 * w for x, w in zip(zip(*actions[i : k - max(15, least // 2)]), ways)) >= 2:
            out[episodes[i]] = (i - begins, k - i)
        i = k
    return out


def told(f: dict | None) -> dict:
    """{episode: [sentences]}"""
    out: dict = {}
    f = f or {}
    by: dict = {}
    for e, j, x in f.get("scale") or []:
        by.setdefault(e, []).append(f"joint {j} goes {x:.0%} as far")
    for e, j, x in f.get("zero") or []:
        by.setdefault(e, []).append(f"joint {j} ends up {x:+.3g} beside it")
    for e, x in by.items():
        out.setdefault(e, []).append("for the same command, " + ", ".join(x[:4]) + (f" and {len(x) - 4} more" if len(x) > 4 else "") + " compared with the other episodes")
    for e, x in f.get("delay") or []:
        out.setdefault(e, []).append(f"the arm follows its commands {abs(x)} frames {'later' if x > 0 else 'earlier'} than in the other episodes")
    return out
