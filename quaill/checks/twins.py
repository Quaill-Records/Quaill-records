"""Do the several motion sensors of one aircraft agree?

Most autopilots carry two or three gyroscopes and accelerometers and record them all. They sit in the same box, so averaged over a second they
must feel the same turning and the same push. Where they don't, one of them was wrong or disturbed, or its record was changed: whoever changes
the numbers of one has to change the others alike. This works in level flight too, where turning and attitude say little, and it needs nothing
that the autopilot worked out itself. A cut takes the same piece out of all of them, so this doesn't see it.
"""
from __future__ import annotations

import math
from statistics import median

SECOND = 1_000_000  # us that one comparison covers: vibration is stored too rarely to be compared reading by reading
ENOUGH = 8  # readings in it
# unit: (how far apart they may be, the share of the size that is allowed on top). On many aircraft one of the sensors shakes more than the
# other, so twice the scatter of that second and twice what is usual in this flight are allowed as well: without those two, 40 of 106 flights
# of other people's aircraft were named, with them none
LIMITS = {"gyroscope": (1.0, 0.05), "accelerometer": (2.5, 0.0)}
SHAKES, USUAL = 2, 2
ALWAYS = {"gyroscope": 3.0, "accelerometer": 2.0}  # usually farther apart than this: they don't fit at all, and a place says nothing
UNITS = {"gyroscope": "degrees a second", "accelerometer": "m/s2"}


def _apart(a: list[tuple], b: list[tuple], limit: tuple[float, float]) -> tuple[float, float, list[list]]:
    """a, b: [(us, x, y, z)], stored at the same moments. (how far apart they usually are, the most within the limit, [[from, to, apart]] beyond it)"""
    other = {r[0]: r for r in b}
    both = [(r, other[r[0]]) for r in a if r[0] in other and all(map(math.isfinite, (*r[1:], *other[r[0]][1:])))]
    seconds, i = [], 0
    while i < len(both):
        j = i
        while j < len(both) and both[j][0][0] < both[i][0][0] + SECOND:
            j += 1
        w = both[i:j]
        if len(w) >= ENOUGH:
            d, c = max((abs(median(p[c] - q[c] for p, q in w)), c) for c in (1, 2, 3))  # the middle one: a single damaged reading doesn't count
            middle = median(p[c] - q[c] for p, q in w)
            scatter = median(abs(p[c] - q[c] - middle) for p, q in w)
            size = max(median(max(map(abs, r[k][1:])) for r in w) for k in (0, 1))
            seconds.append((w[0][0][0], w[-1][0][0], d, limit[0] + limit[1] * size + SHAKES * scatter))
        i = j
    usual = median(s[2] for s in seconds) if seconds else 0.0
    most, places = 0.0, []
    for start, end, d, most_here in seconds:
        if d <= most_here + USUAL * usual:
            most = max(most, d)
        elif places and start - places[-1][1] < 2 * SECOND:
            places[-1][1], places[-1][2] = end, max(places[-1][2], d)
        else:
            places.append([start, end, d])
    return usual, most, places


def agree(sensors: dict[str, dict[int, list[tuple]]]) -> dict | None:
    """sensors: {"gyroscope": {number: [(us, x, y, z)]}, "accelerometer": ...} in degrees/s and m/s2.
    {kind: {"count", "most", "always", "places": [{"from", "to", "apart", "pair"}]}}, or None where there is only one of each. always: how far
    apart two of them usually are, where that is too far for an answer"""
    out = {}
    for kind, each in sensors.items():
        numbers = sorted(n for n, rows in each.items() if len(rows) >= 100)
        if len(numbers) < 2:
            continue
        most, places, always = 0.0, [], None
        for k, a in enumerate(numbers):
            for b in numbers[k + 1:]:
                usual, m, p = _apart(each[a], each[b], LIMITS[kind])
                if usual > ALWAYS[kind]:
                    always = max(always or 0.0, round(usual, 1))
                    continue
                most = max(most, m)
                places += [{"from": x, "to": y, "apart": round(d, 1), "pair": [a + 1, b + 1]} for x, y, d in p]
        out[kind] = {"count": len(numbers), "most": round(most, 2), "always": always, "places": sorted(places, key=lambda p: (p["from"], -p["apart"]))}
    return out or None


def _odd(places: list[dict], count: int) -> int | None:
    """with three or more, the one that is in every pair that doesn't agree"""
    pairs = [set(p["pair"]) for p in places]
    same = set.intersection(*pairs) if pairs else set()
    return min(same) if count > 2 and len(same) == 1 else None


def reported(found: dict | None, rows: list, at) -> None:
    """a row for a flight report; it changes no other answer"""
    if not found:
        return
    asked = "Do its several motion sensors agree?"
    has = " and ".join(f"{v['count']} {k}s" for k, v in found.items())
    wrong = {k: v for k, v in found.items() if v["places"]}
    never = " ".join(f"Two of its {k}s are {v['always']:g} {UNITS[k]} apart for most of the flight: one shakes much more, was never set right or is broken, or its whole record was changed." for k, v in found.items() if v["always"])
    if not wrong and never:
        rows.append((asked, "Can't tell", f"It recorded {has}. {never}"))
        return
    if not wrong:
        rows.append((asked, "Yes", f"It recorded {has}. Averaged over a second they were never more than " + " and ".join(f"{max(v['most'], 0.1):.1f} {UNITS[k]}" for k, v in found.items()) + " apart. Whoever changes one of them has to change the others alike."))
        return
    told = []
    for k, v in wrong.items():
        p, odd = v["places"], _odd(v["places"], v["count"])
        firsts, last = [], -math.inf
        for x in p:  # the same stretch, seen by several pairs, is told once
            if x["from"] > last:
                firsts.append(dict(x))
            else:
                firsts[-1]["to"], firsts[-1]["apart"] = max(firsts[-1]["to"], x["to"]), max(firsts[-1]["apart"], x["apart"])
            last = firsts[-1]["to"]
        told.append(f"Its {k}s are up to " + "; ".join(f"{x['apart']:g} {UNITS[k]} apart from {at(x['from'])} to {at(x['to'])}" for x in firsts[:4]) + (f"; and {len(firsts) - 4} more places" if len(firsts) > 4 else "") + (f". Number {odd} is the one that differs from the rest" if odd else "") + ".")
    rows.append((asked, "Not everywhere", f"It recorded {has}. {' '.join(told)}{' ' + never if never else ''} They sit in the same aircraft, so one was broken or disturbed then, or its record was changed. This can't tell which: it is a place to look at, not a sign of a change."))
