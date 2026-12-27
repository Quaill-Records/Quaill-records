"""Do two records of the same movement, inside one log, still fit each other?

An autopilot stores how fast it turns, and also which way it points. The first added up has to give the second. An honest flight keeps to that
within a tenth of a degree. Somebody who changes the turning rates, puts others there (with noise added, too), or cuts a piece out and corrects
every clock and count, breaks it: the drone would have to jump from one position into another without turning. To hide that, all the
records of movement have to be changed so that they fit each other again.
"""
from __future__ import annotations

import math
from bisect import bisect_left, bisect_right
from statistics import median

from .closed import _times

WINDOW = 0.6  # s that one comparison covers: the two are not stored at the same instants
LEAST = 2.0  # degrees that they may be apart
SHARE = 0.15  # and this much of what it turned meanwhile: in a shake the few stored readings don't add up exactly
BROKEN, AMOUNT = 4.0, 0.4  # degrees that are usual then, and the share of the turning: honest flights had 2.0 at most, attacked gyroscopes 7.0 and 0.52 at least
ROUGH = 2.0  # and, for ArduPilot, so many times what the turning between two stored readings may hide: half of what changed from one to the next,
# over that time. Many of its logs keep 25 readings a second. PX4 keeps far more, and there it only cost found edits
SPARSE = 0.05  # s between two readings of the gyroscope: with fewer, what a shaking aircraft turned meanwhile is lost
START = 10.0  # s in which the autopilot is still finding out which way is up
ANEW = 5.0  # degrees of tilt that a reset, counted by the autopilot itself, is worth a word: honest flights nearly always reset the heading only
BLOW = 40.0  # m/s2: a landing, a fall or a hit. The stored readings are too few to add up then, and the autopilot may be off for a while after
STILL = (0.8, 0.1)  # m/s2 from gravity, and rad/s: nothing that flies is that quiet
ATONCE = 1_000_000  # us from the start of a misfit in which the blow must come that explains it: one comparison covers 0.6 s. What was wrong before it hit something isn't the blow's doing
AFTER = 300_000_000  # us that the autopilot may take to find its attitude again after one
BEFORE = 3.0  # s in which an autopilot that missed some readings takes back what it got wrong meanwhile
OWN = 6.0  # and so many times what this log is usually apart by

CAUSES = {  # what the log itself shows there
    "heading": " (its heading was swung by {} degrees that the gyroscope didn't feel, as with a disturbed compass)",
    "amount": " (the gyroscope gets even the amount of turning wrong, as when it is broken or disturbed)",
    "readings": " (readings of the gyroscope are missing just before)",
}

def _steps(turns: list[tuple], points: list[tuple]) -> list[tuple]:
    """[(time, dt, the turn that is missing between two readings: x, y, z in rad, which way is down, how much it turned by the readings, and by the attitude, what may have
    happened between the readings, squared)]"""
    ts = [r[0] for r in turns]
    usual = median(b - a for a, b in zip(ts, ts[1:]))
    hole = max(0.1, 4 * usual)

    def rate(i: int, t: float):
        """at time t, between the readings i-1 and i; None in a hole"""
        if not 0 < i < len(turns) or ts[i] - ts[i - 1] > hole:
            return None
        p, q = turns[i - 1], turns[i]
        f = (t - p[0]) / (q[0] - p[0]) if q[0] > p[0] else 0.0
        return [x + (y - x) * f for x, y in zip(p[1:], q[1:])]

    out: list[tuple] = []
    last = points[0]
    for point in points[1:]:
        dt = point[0] - last[0]
        if dt < 0.045:
            continue
        if dt > 0.5 or point[2:] != last[2:]:  # a hole, or the autopilot set its attitude anew and counted that
            last = point
            continue
        i, t, q, turned, between = bisect_right(ts, last[0]), last[0], last[1], 0.0, 0.0
        w0 = rate(i, t)
        while w0:
            if i < len(ts) and ts[i] < point[0]:
                t1, w1 = ts[i], turns[i][1:] if ts[i] - ts[i - 1] <= hole else None
            else:
                t1, w1 = point[0], rate(i, point[0])
            if w1 is None:
                w0 = None
                break
            h = [(x + y) / 2 * (t1 - t) for x, y in zip(w0, w1)]
            size = math.sqrt(sum(x * x for x in h))
            turned += size
            between += (math.dist(w0, w1) / 2 * (t1 - t)) ** 2
            k = math.sin(size / 2) / size if size > 1e-9 else 0.5
            q = _times(q, (math.cos(size / 2), h[0] * k, h[1] * k, h[2] * k))
            t, w0 = t1, w1
            if t1 >= point[0]:
                break
            i += 1
        if w0:
            a, b, c, d = q
            r = _times((a, -b, -c, -d), point[1])
            s = 2.0 if r[0] >= 0 else -2.0
            w, x, y, z = point[1]
            down = (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y))
            p = last[1]
            went = 2 * math.acos(min(1.0, abs(_times((p[0], -p[1], -p[2], -p[3]), point[1])[0])))
            out.append((point[0], dt, s * r[1], s * r[2], s * r[3], down, turned, went, between))
        last = point
    return out


def _sums(rows: list[tuple], first: int) -> list[list[float]]:
    """each column from `first` on, added up from the start: any stretch is then one subtraction"""
    out = []
    for c in range(first, len(rows[0])):
        total = [0.0]
        for r in rows:
            total.append(total[-1] + r[c])
        out.append(total)
    return out


def misfits(turns: list[tuple], points: list[tuple], rough: float = 0.0) -> dict | None:
    """what compared() finds, or None where the two are too far apart all the time to say anything about one place"""
    d = compared(turns, points, rough)
    return None if d and d.get("unsure") else d


def compared(turns: list[tuple], points: list[tuple], rough: float = 0.0) -> dict | None:
    """turns: [(seconds, rad/s around x, y, z)], points: [(seconds, quaternion)], with
    the autopilot's count of its own resets as a third item where it keeps one.
    {"usual": degrees, "places": [{"from", "to", "degrees"}]}, or None where there is too little. "unsure": they are apart all the time, and nothing in the log says why. Only the tilt is held against the
    turning: gravity settles that all the time. The heading is set anew in flight, by the compass or the satellites, in one honest jump"""
    turns = [r for r in turns if all(map(math.isfinite, r))]
    points = [r for r in points if all(map(math.isfinite, r[1])) and 0.9 < sum(x * x for x in r[1]) < 1.1]
    if len(turns) < 500 or len(points) < 100:
        return None
    if median(b[0] - a[0] for a, b in zip(turns, turns[1:])) > SPARSE:
        return None
    steps = _steps(turns, points)
    steps = [x for x in steps if x[0] > points[0][0] + START]
    if len(steps) < 100:
        return None
    error = [median(s[c] / s[1] for s in steps) for c in (2, 3, 4)]  # the sensor's constant error, which the autopilot subtracts
    windows = _windows(steps, error)
    usual, broken = median(w[2] for w in windows), False
    if usual > 1:
        # a sensor that sits in another direction than the one that is reported measures the right amount of turning around other axes. One
        # that is broken or disturbed for most of the flight gets the amount wrong as well
        busy = [abs(s[7] - s[6]) / max(s[6], s[7]) for s in steps if max(s[6], s[7]) > 0.0175]
        if usual < BROKEN or len(busy) < 100 or median(busy) < AMOUNT:
            return {"usual": round(usual, 3), "places": [], "unsure": True}
        windows = _windows(steps, [0.0, 0.0, 0.0])  # its constant error can't be told from the rest
        broken = True
    places: list[dict] = []
    limit = LEAST if broken else max(LEAST, OWN * usual)
    for a, b, tilt, turned, swung, between in windows:
        if tilt <= limit + SHARE * turned + rough * between:
            continue
        if places and a <= places[-1]["to"] + 1:
            here = places[-1]
            here["to"], here["degrees"], here["windows"] = b, max(here["degrees"], round(tilt, 1)), here["windows"] + 1
            here["swung"] = max(here["swung"], round(swung))
        else:
            places.append({"from": a, "to": b, "degrees": round(tilt, 1), "swung": round(swung), "windows": 1, **({"why": "amount"} if broken else {})})
    # a jump is in every window that reaches over it; what shows in one or two of them only is a shake at the edge of what adds up
    return {"usual": round(usual, 3), "places": [{k: v for k, v in p.items() if k != "windows"} for p in places if p["windows"] >= 3]}


def _windows(steps: list[tuple], error: list[float]) -> list[tuple]:
    """[(from, to, tilt that doesn't fit, turned, heading that doesn't fit, what the readings may hide)] in degrees, for every step the time before it"""
    rows = []
    for t, dt, x, y, z, down, turned, _, between in steps:
        v = [e - m * dt for e, m in zip((x, y, z), error)]
        head = sum(a * b for a, b in zip(v, down))
        rows.append((t, dt, *(a - head * b for a, b in zip(v, down)), turned, abs(head), between))
    at, sums = [r[0] for r in rows], _sums(rows, 2)
    windows = []
    for i, r in enumerate(rows):
        j = bisect_left(at, r[0] - WINDOW)
        x, y, z, turned, swung = (math.degrees(c[i + 1] - c[j]) for c in sums[:5])
        between = math.degrees(math.sqrt(max(0.0, sums[5][i + 1] - sums[5][j] - max(x[7] for x in rows[j : i + 1]))))  # a shaking aircraft is rough in every step, a cut in one
        once = math.degrees(max(x[6] for x in rows[j : i + 1]))  # a compass drags the heading along; a cut moves it in one step
        windows.append((rows[j][0] - rows[j][1], r[0], math.sqrt(x * x + y * y + z * z), turned, swung if once < swung / 2 else 0.0, between))
    return windows


def drives(rows: list[tuple]) -> dict | None:
    """The same for a robot on wheels: does its speed, added up, give the place that it reports? rows: [(seconds, x, y, heading, forward,
    sideways, turning)] of one odometry topic. {"usual": share of the way, "places": [{"from", "to", "metres", "degrees"}]}, or None where the
    place comes from somewhere else too, such as a map or satellites: that is corrected in jumps, honestly"""
    steps = []
    rows = [r for r in rows if all(map(math.isfinite, r))]
    for p, q in zip(rows, rows[1:]):
        dt = q[0] - p[0]
        if not 0 < dt < 0.5:
            continue
        if max(map(abs, q[1:4])) < 0.02 < max(map(abs, p[1:4])) and math.hypot(q[1] - p[1], q[2] - p[2]) > 0.1:
            continue  # it was set back to zero, which programs do at a new start; a cut doesn't end just there
        turn = math.remainder(q[3] - p[3], math.tau)
        ahead, aside, spin = ((a + b) / 2 * dt for a, b in zip(p[4:], q[4:]))
        way = p[3] + turn / 2
        x = q[1] - p[1] - ahead * math.cos(way) + aside * math.sin(way)
        y = q[2] - p[2] - ahead * math.sin(way) - aside * math.cos(way)
        steps.append((p[0], q[0], x, y, math.remainder(turn - spin, math.tau), max(math.hypot(ahead, aside), math.hypot(q[1] - p[1], q[2] - p[2])), max(abs(spin), abs(turn))))
    if len(steps) < 100:
        return None
    at, sums = [s[1] for s in steps], _sums(steps, 2)
    windows = []
    for i, s in enumerate(steps):
        j = bisect_left(at, s[1] - WINDOW)
        x, y, spin, way, turned = (c[i + 1] - c[j] for c in sums)
        windows.append((steps[j][0], s[1], math.hypot(x, y), abs(spin), way, turned))
    moving = [w for w in windows if w[4] > 0.03 or w[5] > 0.05]
    if len(moving) < 30:
        return None
    share = lambda f, c: sorted(w[c] / (w[4] + 0.02 if c == 2 else w[5] + 0.02) for w in moving)[int(f * (len(moving) - 1))]  # noqa: E731
    if share(0.5, 2) > 0.1 or share(0.5, 3) > 0.15:
        return None
    off, spun = max(0.15, 4 * share(0.75, 2)), max(0.2, 4 * share(0.75, 3))
    # wheels that are added up fit to the millimetre, so what this log is usually off by is the measure
    own = lambda c: sorted(w[c] for w in moving)[9 * len(moving) // 10]  # noqa: E731
    metres, spins = max(0.15, 3 * own(2)), max(0.12, 3 * own(3))  # honest corrections, by a laser or a motion sensor, were up to 0.3 m and 6 degrees
    places: list[dict] = []
    for a, b, far, spin, way, turned in windows:
        if far <= metres + off * way and spin <= spins + spun * turned:
            continue
        new = {"from": a, "to": b, "metres": round(far, 2), "degrees": round(math.degrees(spin), 1)}
        if places and a <= places[-1]["to"] + 1:
            places[-1] = {"from": places[-1]["from"], "to": b, **{k: max(places[-1][k], new[k]) for k in ("metres", "degrees")}}
        else:
            places.append(new)
    return {"usual": round(share(0.5, 2), 4), "places": places}


def drove_on(rows: list[tuple]) -> list[dict]:
    """Where a sender's clock steps ahead of the log's, for good: did the robot drive on for just that long? Then the time did pass, and the
    log doesn't show it. A clock that was set moves no robot, so one sender is enough here. rows: as in drives(), by the sender's clock, with
    the log's time (s) as the eighth. [{"at", "size": s, "metres", "degrees"}], at by the log's time"""
    out = []
    lag = [r[7] - r[0] for r in rows]
    for i in range(10, len(rows) - 10):
        p, q = rows[i - 1], rows[i]
        passed, shown = q[0] - p[0], q[7] - p[7]
        size = median(lag[i - 10 : i]) - median(lag[i : i + 10])
        if not 0.3 < size < 6 or abs(lag[i - 1] - lag[i] - size) > max(0.1, size / 5) or shown < 0:
            continue
        if sorted(lag[:i])[i // 50] - median(lag[i : i + 10]) < size / 2:
            continue  # a recorder that had fallen behind and catches up: it only comes back to the lag it had before
        ahead, aside, spin = ((a + b) / 2 for a, b in zip(p[4:7], q[4:7]))
        speed, way = math.hypot(ahead, aside), math.hypot(q[1] - p[1], q[2] - p[2])
        turn = abs(math.remainder(q[3] - p[3], math.tau))
        for went, rate, least in ((way, speed, 0.05), (turn, abs(spin), 0.08)):  # m, rad
            long, short = rate * passed, rate * shown
            if long - short > least and abs(went - long) < 0.3 * long and went - short > 0.6 * (long - short):
                out.append({"at": p[7], "size": round(size, 2), "metres": round(way, 2), "degrees": round(math.degrees(turn), 1)})
                break
    return out


def flown(rows: list[tuple]) -> dict | None:
    """The same for the way an aircraft took: its speed, added up, against its position. This sees edits and cuts in level flight, where the
    tilt says nothing. rows: [(us, x, y, vx, vy, how often it was set anew)] in m. {"usual": m, "places": [{"from", "to", "metres"}]}, or None"""
    steps = []
    for p, q in zip(rows, rows[1:]):
        dt = (q[0] - p[0]) / 1e6
        if 0 < dt < 0.5 and p[5] == q[5] and p[0] > rows[0][0] + START * 1e6:
            mx, my = (p[3] + q[3]) / 2 * dt, (p[4] + q[4]) / 2 * dt
            steps.append((p[0], q[0], q[1] - p[1] - mx, q[2] - p[2] - my, math.hypot(mx, my)))
    if len(steps) < 100:
        return None
    at, sums = [s[1] for s in steps], _sums(steps, 2)
    windows = []
    for i, s in enumerate(steps):
        j = bisect_left(at, s[1] - 1_000_000)
        x, y, way = (c[i + 1] - c[j] for c in sums)
        windows.append((steps[j][0], s[1], math.hypot(x, y), way))
    # a position estimate is pulled back to the satellites now and then: how far, this log says itself
    usual = sorted(w[2] for w in windows)[99 * len(windows) // 100]
    if usual > 1:
        return None
    places: list[dict] = []
    for a, b, off, way in windows:
        if off <= max(0.5, 4 * usual) + 0.15 * way:
            continue
        if places and a <= places[-1]["to"] + 1_000_000:
            places[-1]["to"], places[-1]["metres"], places[-1]["windows"] = b, max(places[-1]["metres"], round(off, 1)), places[-1]["windows"] + 1
        else:
            places.append({"from": a, "to": b, "metres": round(off, 1), "windows": 1})
    return {"usual": round(usual, 3), "places": [{k: v for k, v in p.items() if k != "windows"} for p in places if p["windows"] >= 3]}


def anew(turns: list[tuple], points: list[tuple]) -> list[dict]:
    """where the autopilot counted a reset of its own attitude and the tilt really jumped. Same rows as for misfits, times in seconds"""
    ts, out = [r[0] for r in turns], []
    for p, q in zip(points, points[1:]):
        if p[2:] == q[2:] or q[0] < points[0][0] + START:
            continue
        near = turns[max(0, bisect_left(ts, p[0]) - 3) : bisect_right(ts, q[0]) + 3]
        for _, _, x, y, z, down, *_ in _steps(near, [p[:2], q[:2]]) if len(near) > 2 else []:
            head = sum(a * b for a, b in zip((x, y, z), down))
            tilt = math.degrees(math.dist((x, y, z), [head * d for d in down]))
            if tilt > ANEW:
                out.append({"at": q[0], "degrees": round(tilt)})
    return out


def held_together(streams: dict, way: bool = False, shaken: list | tuple = (), bar: float = 0.0) -> dict | None:
    """both for what checks/closed.py read from a flight log; times in us there and in the places. way: an ArduPilot log: look at the position too. PX4's is
    pulled about so much in honest flights that it isn't worth it there. shaken: [(us, m/s2)] of the accelerometer; a misfit that begins with
    a blow, and those after it, go to "blows": they say nothing about a change. bar: degrees
    up to which this autopilot corrects itself in honest flights without a word; such places are called "small" in it"""
    turns, points = [(r[0] / 1e6, *r[1:]) for r in streams["gyro"]], [(r[0] / 1e6, *r[1:3]) for r in streams["att"]]
    d = compared(turns, points, ROUGH if way else 0.0)
    unsure = d["usual"] if d and d.get("unsure") else None
    d = None if unsure else d
    f = flown(streams["pos"]) if way else None
    if not d and not f and not unsure:
        return None
    places = [{**p, "from": int(p["from"] * 1e6), "to": int(p["to"] * 1e6)} for p in d["places"]] if d else []
    blows: list[dict] = []
    held: list[dict] = []
    small: list[dict] = []
    last = None
    ts = [r[0] for r in turns]
    hole = max(0.09, 4 * median(b - a for a, b in zip(ts, ts[1:]))) if len(ts) > 1 else math.inf
    holes = [b for a, b in zip(ts, ts[1:]) if b - a > hole]
    at_a, at_g = [t for t, _ in shaken], [r[0] for r in turns]
    for p in places:
        felt = [a for _, a in shaken[bisect_left(at_a, p["from"]) : bisect_right(at_a, p["to"])]]
        turned = max((max(map(abs, r[1:])) for r in turns[bisect_left(at_g, p["from"] / 1e6) : bisect_right(at_g, p["to"] / 1e6)]), default=1.0)
        if len(felt) > 9 and max(abs(a - 9.81) for a in felt) < STILL[0] and turned < STILL[1]:
            continue  # it stands on the ground, and the autopilot slowly takes back what a landing did to its attitude
        hard = max((a for t, a in shaken if p["from"] - 1_000_000 < t < min(p["to"], p["from"] + ATONCE)), default=0.0)
        later = [t for t, a in shaken if p["from"] + ATONCE <= t < p["to"] and a > BLOW]
        before, last = last, p["from"] if hard > BLOW else last
        if later and before is None and hard <= BLOW:
            last = later[0]  # it hit something in the middle of it: that explains what comes after, not this
            p["before_blow"] = round((last - p["from"]) / 1e6, 1)  # s
        elif last is not None and p["from"] - last < AFTER and p.get("why") != "amount":  # no blow upsets a sensor for most of a flight
            blows.append({**p, "g": round(hard / 9.81, 1) if hard > BLOW else None})
            continue
        if p.get("why"):
            pass  # known already
        elif p.get("swung", 0) >= 2 * p.get("degrees", math.inf):
            p["why"] = "heading"
        elif any(p["from"] / 1e6 - BEFORE < t < p["to"] / 1e6 for t in holes):
            p["why"] = "readings"
        (small if p.get("degrees", bar) < bar else held).append(p)
    places = held
    return {"unsure": unsure, "blows": blows, "small": small, "usual": d and d["usual"], "way": f and f["usual"], "places": sorted(places + (f["places"] if f else []), key=lambda p: p["from"]), "anew": [{**x, "at": int(x["at"] * 1e6)} for x in anew(turns, points)] if d else []}


def reported(found: dict | None, rows: list, at, head: str, sub: str) -> tuple[str, str]:
    """puts it into a flight report: a row, and what follows from it for the others; rows are changed in place"""
    asked = "Do its own records of movement fit each other?"
    if not found:
        rows.append((asked, "Can't tell", "It takes the turning rates and the attitude, often enough and from the same axes."))
        return head, sub
    places = found["places"]
    jumps = "".join(f" At {at(x['at'])} the autopilot set its own attitude anew, by {x['degrees']} degrees, and counted that: it had been wrong, as after a blow or with a failing sensor." for x in found.get("anew", [])[:3])
    if blows := found.get("blows"):
        b = blows[0]
        again = ", and again later" if len(blows) > 1 else ""
        said = f"At {at(b['from'])} the accelerometer shows a blow of {b['g']:g} g, and there turning" if b["g"] else f"At {at(b['from'])}, after the blow, turning"
        jumps += f" {said} and attitude are {b['degrees']:g} degrees apart{again}. A blow alone does that, so it isn't held against the log."
    if small := found.get("small"):
        jumps += f" At {at(small[0]['from'])} they are {small[0]['degrees']:g} degrees apart{f', and in {len(small) - 1} more places a little' if len(small) > 1 else ''}. This kind of autopilot corrects itself by that much in honest flights, so it isn't held against the log."
    apart = f"The turning that it recorded, added up, is usually {found['unsure']:.1f} degrees away from the attitude that it reports. Nearly all flights stay within half a degree. Either the gyroscope was disturbed or broken, or it sits in another direction than the log says. A change of these records wouldn't show here." if found.get("unsure") else ""
    if not places and apart:
        rows.append((asked, "Can't tell", apart + (" The speed, added up, gives the position." if found["way"] is not None else "") + jumps))
        return head, sub
    jumps += f" {apart}" if apart else ""
    if not places:
        fits = [f"The turning that it recorded, added up, gives the attitude that it reports, usually to within {max(0.01, found['usual']):.2f} degrees."] if found["usual"] is not None else []
        fits += ["The speed, added up, gives the position."] if found["way"] is not None else []
        rows.append((asked, "Except after a blow" if blows else "Nearly" if small else "Yes", " ".join(fits) + " Whoever changes one of these, or cuts a piece out while it moves, has to change the others to match." + jumps))
        return head, sub
    each = lambda p: f"{at(p['from'])} to {at(p['to'])}, " + (f"turning and attitude are {p['degrees']:g} degrees apart" if "degrees" in p else f"speed and position are {p['metres']:g} m apart") + (f", and that began {p['before_blow']:g} s before the first blow" if p.get("before_blow") else "") + CAUSES.get(p.get("why"), "").format(p.get("swung"))  # noqa: E731
    named = "; ".join(map(each, places[:5])) + (f"; and {len(places) - 5} more places" if len(places) > 5 else "")
    sensor = any("degrees" in p for p in places)
    lost = any("metres" in p for p in places)
    why = ", ".join((["a motion sensor or the compass failed", "readings were lost", "the aircraft hit something"] if sensor else []) + (["the satellites were lost and came back"] if lost else []))
    rows.append((asked, "Not everywhere", f"What it recorded doesn't add up here: {named}. Either {why}, or the record was changed there. This can't tell which{', and about five in a hundred honest flights show it too' if sensor else ''}: it is a place to look at, not a sign of a change." + jumps))
    return head, sub
