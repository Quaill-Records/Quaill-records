"""Was a piece cut out of a flight log and the clock closed over it?

An edit like that leaves no gap in the timestamps. But the aircraft flew on in the missing time, and other parts of the log went on counting:
the battery's used charge, the clock of the GPS satellites, the attitude, the position. At the cut they all jump at one instant, further than
the current, the turn rate and the speed written next to them allow. Each witness is judged against its own neighbours (4 seconds each way).
One witness alone accuses nobody: position estimates are corrected in flight, a crash shakes everything, receivers set their clocks.

Input, times in us:
 att [(t, (w, x, y, z), reset count)]   gyro [(t, x, y, z)] rad/s   pos [(t, x, y, vx, vy, reset count)] m   hgt [(t, z, vz, reset count)]
 bat [(t, A, mAh used)]   gps [(t, us of GPS or UTC time)]
"""
from __future__ import annotations

import math

AROUND = 4_000_000  # us of neighbours on each side
FLOOR = {"tilt": 0.0035, "turn": 0.006, "place": 0.03, "height": 0.03, "battery": 0.05, "gps": 0.05}  # rad, rad, m, m, s, s: smaller jumps are noise
OUT = 2.0  # how far a jump must stand out from the largest one nearby
AMPS = 0.5


def _times(p, q):
    w, x, y, z = p
    a, b, c, d = q
    return w * a - x * b - y * c - z * d, w * b + x * a + y * d - z * c, w * c - x * d + y * a + z * b, w * d + x * c - y * b + z * a


def _attitude(att, gyro):
    """[(from, to, unexplained tilt, unexplained change of heading)]: the attitude's change against the turn rate, summed up"""
    if len(att) < 20 or len(gyro) < 20:
        return []
    out, j = [], 0
    every = max(1, round(50_000 * (len(att) - 1) / max(1, att[-1][0] - att[0][0])))
    att = att[::every]
    for p, q in zip(att, att[1:]):
        while j + 1 < len(gyro) and gyro[j + 1][0] <= p[0]:
            j += 1
        i, t, now = j, p[0], p[1]
        while t < q[0]:
            a, b = gyro[i], gyro[min(i + 1, len(gyro) - 1)]
            e = min(q[0], b[0]) if b[0] > t else q[0]
            m = min(1.0, max(0.0, ((t + e) / 2 - a[0]) / (b[0] - a[0]))) if b[0] > a[0] else 0.0
            w = [x + (y - x) * m for x, y in zip(a[1:], b[1:])]
            h = (e - t) / 2e6
            n = math.hypot(*w) * h
            s = math.sin(n) / n * h if n > 1e-9 else h
            now = _times(now, (math.cos(n), w[0] * s, w[1] * s, w[2] * s))
            t = e
            i = min(i + 1, len(gyro) - 1)
        w, x, y, z = now
        e = _times(q[1], (w, -x, -y, -z))
        if p[2] == q[2]:
            out.append((p[0], q[0], 2 * math.hypot(e[1], e[2]), 2 * abs(e[3])))
    return out


def _seconds(bat):
    """[(from, to, s)]: how much longer the battery must have run than the clock says"""
    out = []
    for (t, i, c), (u, k, d) in zip(bat, bat[1:]):
        if u > t and (i + k) / 2 > AMPS and d > c:
            out.append((t, u, max(0.0, (d - c) * 7.2 / (i + k) - (u - t) / 1e6)))
    return out


def _late(gps):
    """[(from, to, s)]: how much further the satellites' clock went than the log's"""
    return [(x[0], y[0], abs(y[1] - x[1] - y[0] + x[0]) / 1e6) for x, y in zip(gps, gps[1:])]


def _stands_out(rows, name):
    """[(from, to, how many times the largest one nearby, size)]"""
    out, a, b, n = [], 0, 0, len(rows)
    usual = sorted(r[1] - r[0] for r in rows)[n // 2] if n else 0
    v = [r[2] for r in rows]
    for k, (t, u, x) in enumerate(rows):
        while rows[a][0] < t - AROUND:
            a += 1
        while b < n and rows[b][1] <= u + AROUND:
            b += 1
        if u - t > 2.5 * usual or k - a < 4 or b - k < 5 or x < OUT * max(FLOOR[name], v[k - 1], v[k + 1]):  # a gap that the clock shows isn't hidden
            continue
        level = max(FLOOR[name], max(v[a:k]), max(v[k + 1 : b]))
        if x >= OUT * level:
            out.append((t, u, x / level, x))
    return out


def witnesses(s: dict) -> dict:
    a, p, h = _attitude(s["att"], s["gyro"]), s["pos"], s["hgt"]
    move = [(x[0], y[0], math.hypot(y[1] - x[1] - (x[3] + y[3]) * (y[0] - x[0]) / 2e6, y[2] - x[2] - (x[4] + y[4]) * (y[0] - x[0]) / 2e6)) for x, y in zip(p, p[1:]) if x[5] == y[5]]
    rise = [(x[0], y[0], abs(y[1] - x[1] - (x[2] + y[2]) * (y[0] - x[0]) / 2e6)) for x, y in zip(h, h[1:]) if x[3] == y[3]]
    return {"tilt": _stands_out([x[:3] for x in a], "tilt"), "turn": _stands_out([(*x[:2], x[3]) for x in a], "turn"), "place": _stands_out(move, "place"),
            "height": _stands_out(rise, "height"), "battery": _stands_out(_seconds(s["bat"]), "battery"), "gps": _stands_out(_late(s["gps"]), "gps")}


GROUP = {"tilt": "attitude", "turn": "attitude", "place": "position", "height": "position", "battery": "battery", "gps": "gps"}


def closed_cuts(s: dict) -> list[dict]:
    """[{"from", "to", "who": {witness: (times the largest nearby, size)}, "seconds": missing time}]: at least two kinds of witness jump
    within one moment, one of them the battery or the GPS clock (GPS and position alone don't count), and none of them does so by itself elsewhere in this log. Empty: nothing found, which isn't proof that nothing is missing."""
    found = witnesses(s)
    out: list[dict] = []
    for a, b, n, r, x in sorted((a, b, n, r, x) for n, rows in found.items() for a, b, r, x in rows):
        if out and a < out[-1]["to"] and n not in out[-1]["who"]:
            out[-1]["from"], out[-1]["to"] = max(a, out[-1]["from"]), min(b, out[-1]["to"])
            out[-1]["who"][n] = (r, x)
        else:
            out.append({"from": a, "to": b, "who": {n: (r, x)}})
    alone: dict[str, list] = {}
    for c in out:
        if len({GROUP[n] for n in c["who"]}) == 1:
            for n, (_, x) in c["who"].items():
                alone.setdefault(n, []).append(x)
    noise = {n: sorted(v)[-2] for n, v in alone.items() if len(v) > 1}  # a witness that often jumps alone must jump further to be believed
    answer = []
    for c in out:
        c["who"] = {n: v for n, v in c["who"].items() if v[1] >= OUT * noise.get(n, 0)}
        groups = {GROUP[n] for n in c["who"]}
        if len(groups) < 2:
            continue
        if not groups & {"battery", "gps"} or groups == {"gps", "position"}:
            continue  # attitude and position come from one estimate, which a failing sensor or a crash moves; a receiver that lost its satellites brings back a new clock and a new position together
        times = [c["who"][n][1] for n in ("gps", "battery") if n in c["who"]]
        c["seconds"] = times[0]
        answer.append(c)
    return answer


# ---- what each kind of log calls these ---------------------------------------------------------------------------------------------------

PX4 = {
    "vehicle_attitude": ("q", "quat_reset_counter"),
    "sensor_combined": ("gyro_rad",),
    "vehicle_local_position": ("x", "y", "z", "vx", "vy", "vz", "xy_valid", "z_valid", "v_xy_valid", "v_z_valid", "xy_reset_counter", "z_reset_counter", "vxy_reset_counter", "vz_reset_counter"),
    "battery_status": ("current_a", "discharged_mah"),
    "vehicle_gps_position": ("time_utc_usec", "fix_type"),
    "sensor_gps": ("time_utc_usec", "fix_type"),
}
ARDUPILOT = {"ATT": {"Roll", "Pitch", "Yaw"}, "IMU": {"GyrX", "GyrY", "GyrZ"}, "XKF1": {"PN", "PE", "PD", "VN", "VE", "VD"}, "NKF1": {"PN", "PE", "PD", "VN", "VE", "VD"},
             "BAT": {"Curr", "CurrTot"}, "CURR": {"Curr", "CurrTot"}, "GPS": {"Status", "GMS", "GWk"}}


def _good(*v) -> bool:
    return all(x is not None and math.isfinite(x) and abs(x) < 1e9 for x in v)


def _quaternion(roll, pitch, yaw):
    a, b, c = roll / 2, pitch / 2, yaw / 2
    return _times(_times((math.cos(c), 0, 0, math.sin(c)), (math.cos(b), 0, math.sin(b), 0)), (math.cos(a), math.sin(a), 0, 0))


def from_px4(rows: dict) -> dict:
    get = lambda name: rows.get(name, [])
    where, gps = get("vehicle_local_position"), max(get("vehicle_gps_position"), get("sensor_gps"), key=len)
    return {
        "att": [r[:3] for r in get("vehicle_attitude") if r[1] and _good(*r[1])],
        "gyro": [(r[0], *r[1]) for r in get("sensor_combined") if r[1] and _good(*r[1])],
        "pos": [(r[0], r[1], r[2], r[4], r[5], (r[11], r[13])) for r in where if _good(r[1], r[2], r[4], r[5]) and r[7] and r[9]],
        "hgt": [(r[0], r[3], r[6], (r[12], r[14])) for r in where if _good(r[3], r[6]) and r[8] and r[10]],
        "bat": [r[:3] for r in get("battery_status") if _good(r[1], r[2])],
        "gps": [r[:2] for r in gps if r[1] and r[1] > 1.4e15 and (r[2] or 0) >= 3],
    }


def from_ardupilot(rows: dict) -> dict:
    first = lambda name, *number: [r for r in rows.get(name, []) if not any(r.get(k, 0) for k in number)]  # several sensors of a kind: the first
    att, where, bat = rows.get("ATT", []), first("XKF1", "C") or first("NKF1", "C"), first("BAT", "Instance", "Inst") or rows.get("CURR", [])
    unit = math.pi / 180 / (100 if att and isinstance(att[0]["Roll"], int) else 1)
    return {
        "att": [(r["TimeUS"], _quaternion(r["Roll"] * unit, r["Pitch"] * unit, r["Yaw"] * unit), 0) for r in att if _good(r["Roll"], r["Pitch"], r["Yaw"])],
        "gyro": [(r["TimeUS"], r["GyrX"], r["GyrY"], r["GyrZ"]) for r in first("IMU", "I") if _good(r["GyrX"], r["GyrY"], r["GyrZ"])],
        "pos": [(r["TimeUS"], r["PN"], r["PE"], r["VN"], r["VE"], 0) for r in where if _good(r["PN"], r["PE"], r["VN"], r["VE"])],
        "hgt": [(r["TimeUS"], r["PD"], r.get("dPD", r["VD"]), 0) for r in where if _good(r["PD"], r.get("dPD", r["VD"]))],
        "bat": [(r["TimeUS"], r["Curr"], r["CurrTot"]) for r in bat if _good(r["Curr"], r["CurrTot"])],
        "gps": [(r["TimeUS"], (r["GWk"] * 604_800_000 + r["GMS"]) * 1000) for r in first("GPS", "I") if r["Status"] >= 3 and r["GWk"] > 1500],
    }


def _judged(rows) -> set:
    """the seconds of the log in which _stands_out could say anything about these rows: it needs enough neighbours on both sides and no gap that the clock shows"""
    out, a, b, n = set(), 0, 0, len(rows)
    usual = sorted(r[1] - r[0] for r in rows)[n // 2] if n else 0
    for k, (t, u, *_) in enumerate(rows):
        while rows[a][0] < t - AROUND:
            a += 1
        while b < n and rows[b][1] <= u + AROUND:
            b += 1
        if u - t <= 2.5 * usual and k - a >= 4 and b - k >= 5:
            out.update(range(t // 1_000_000, u // 1_000_000 + 1))
    return out


def judged(s: dict) -> tuple[int, int]:
    """(seconds of the log in which a cut could show at all, seconds of the log): two kinds of record that closed_cuts believes together"""
    steps = lambda rows: [(x[0], y[0]) for x, y in zip(rows, rows[1:])]
    bat, gps, att = _judged(_seconds(s["bat"])), _judged(steps(s["gps"])), _judged(_attitude(s["att"], s["gyro"]))
    where = _judged(steps(s["pos"])) | _judged(steps(s["hgt"]))
    ends = [r[k][0] for r in s.values() if r for k in (0, -1)]
    return len(bat & (gps | att | where) | gps & att), (max(ends) - min(ends)) // 1_000_000 + 1 if ends else 0


def look(streams: dict) -> tuple[list[dict], str]:
    """the cuts, and what can be said when there are none"""
    counts = [w for k, w in (("bat", "the battery's used charge"), ("gps", "the GPS clock")) if len(streams[k]) > 20]
    if not counts:
        return [], " Neither the battery's used charge nor the GPS clock is in it, so a piece cut out with the times closed again wouldn't show."
    cuts = closed_cuts(streams)
    if cuts:
        return cuts, ""
    could, whole = judged(streams)
    if not could:  # to say "no jump" here would sound like an answer
        return [], " The battery, the GPS clock and the aircraft's movement are recorded too seldom, or not together, so a piece cut out with the times closed again wouldn't show."
    part = f" That could only be checked in {could} of the log's {whole} seconds." if could < 0.8 * whole else ""
    return [], f" {' and '.join(counts)[0].upper()}{' and '.join(counts)[1:]} {'go' if len(counts) > 1 else 'goes'} on without a jump that the clock doesn't show.{part}"


def answered(cuts, note, head, sub, rows, at, long) -> tuple[str, str]:
    """puts what was found into a report: the new headline and the line below it; rows are changed in place"""
    for i, (q, a, why) in enumerate(rows):
        if q.startswith("Is part of the flight missing"):
            rows[i] = (q, a if not cuts else f"Yes, about {long(sum(c['seconds'] for c in cuts) * 1e6)}" + (", and more" if a.startswith("Yes") else ""), (why + note).strip() if not cuts else "The times in the log run on over it." + (f" {why}" if a.startswith("Yes") else ""))
        elif cuts and q.startswith("Was the log changed"):
            rows[i] = (q, "It contradicts itself", why)
    if not cuts:
        return head, sub
    rows.insert(0, row(cuts, at, long))
    first, below = in_front(cuts, at, long)
    return first, f"{below} {head}. {sub}"


def counted_out(rows, gone: int, least: bool = False) -> None:
    """the recorder's own count says that bytes are gone: the row about missing pieces must not say that nothing is; rows are changed in place"""
    for i, (q, a, why) in enumerate(rows):
        if q.startswith("Is part of the flight missing") and not a.startswith("Yes"):
            rows[i] = (q, f"Yes, {'at least ' if least else ''}{gone:,} bytes", "The recorder's own count shows it. " + why.replace("There is no silence longer than two seconds.", "The times in the log run on over it."))


def ahead(streams: dict, at: int, wide: int = 20_000_000) -> dict:
    """{"gps", "battery": [(us, s that it is ahead of the log's clock)]} around a cut: about 0 before it, the missing time after it"""
    out = {}
    near = [x for x in streams["gps"] if abs(x[0] - at) <= wide]
    before = sorted(x[1] - x[0] for x in near if x[0] < at)
    if len(near) > 5 and before:
        zero = before[len(before) // 2]
        out["gps"] = [(t, (v - t - zero) / 1e6) for t, v in near]
    rows = [x for x in streams["bat"] if abs(x[0] - at) <= wide]
    idle = [x[0] for x in rows if x[1] <= AMPS]  # with the motors idle the current says nothing
    first, last = max((t for t in idle if t < at), default=-math.inf), min((t for t in idle if t >= at), default=math.inf)
    rows = [x for x in rows if first < x[0] < last]
    if len(rows) > 5:
        n, line = 0.0, [(rows[0][0], 0.0)]
        for (t, i, c), (u, k, d) in zip(rows, rows[1:]):
            n += (d - c) * 7.2 / (i + k) - (u - t) / 1e6
            line.append((u, n))
        earlier = [x for x in line if x[0] < at]
        if len(earlier) > 3:  # the two sensors of a battery never agree exactly
            (a, x), (b, y) = earlier[0], earlier[-1]
            slope = (y - x) / max(1, b - a)
            out["battery"] = [(t, v - y - slope * (t - b)) for t, v in line]
    return out


def described(cuts: list[dict], streams: dict, clock: int) -> list[dict]:
    """for the report's data. clock: ns to add to the log's own time"""
    out = []
    for n, c in enumerate(cuts):
        lines = ahead(streams, c["from"]) if n < 3 else {}
        out.append({"at_ns": c["from"] * 1000 + clock, "seconds": round(c["seconds"], 2), "shown_by": sorted(c["who"]), "ahead": {k: [[t * 1000 + clock, round(v, 3)] for t, v in x] for k, x in lines.items() if k in c["who"]}})
    return out


# ---- in words ----------------------------------------------------------------------------------------------------------------------------

SAYS = {"battery": "the battery had used more than its current allows", "gps": "the GPS clock was further on", "attitude": "the aircraft was turned otherwise than its turn rate allows", "position": "it was elsewhere than its speed allows"}


def in_front(cuts, at, long) -> tuple[str, str]:
    """at: a time in us as text; long: a duration in us as text"""
    s = sum(c["seconds"] for c in cuts)
    return (f"About {long(s * 1e6)} {'is' if s == 1 else 'are'} missing, and this log's clock doesn't show it",
            f"{'At' if len(cuts) == 1 else f'In {len(cuts)} places, first at'} {at(cuts[0]['from'])} the clock runs on, but several of the aircraft's own measurements jump at once. This shows that a piece is gone, not who removed it or why.")


def row(cuts, at, long) -> tuple[str, str, str]:
    each = []
    for c in cuts[:4]:
        why = [SAYS[g] for g in SAYS if g in {GROUP[n] for n in c["who"]}]
        each.append(f"At {at(c['from'])}, about {long(c['seconds'] * 1e6)}: from one record to the next " + ", ".join(why[:-1]) + f", and {why[-1]}.")
    return "Does the flight's own physics fit the clock?", "No", " ".join(each) + (f" And {len(cuts) - 4} more." if len(cuts) > 4 else "")
