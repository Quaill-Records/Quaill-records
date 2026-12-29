"""DJI flight records (DJIFlightRecord_*.txt), as the app on the phone or the controller writes them: who was in control, a person or the drone?

Versions 1 to 12 are only scrambled and read here. From version 13 on (most drones since 2022) DJI encrypts them, and only DJI hands out the keys."""
from __future__ import annotations

import hashlib
import math
import struct

from .checks.closed_dji import rounds_missing
from .findings import fmt_dur, fmt_rel
from .flight import HOLE, MOST_CHANGES, PAUSE, REACHED, STEP, NotReadable, _both, _size, drift_head, drift_row, too_restless, whose
from .plain import merged, without

OSD, RC, CUSTOM, TIP, WARN, SERIOUS, APP_STICK, VIRTUAL = 1, 4, 5, 9, 10, 24, 29, 33
TEXT = (TIP, WARN, SERIOUS)


def _table() -> list[int]:
    out = []
    for i in range(256):
        for _ in range(8):
            i = i >> 1 ^ (0x95AC9329AC4BC9B5 if i & 1 else 0)
        out.append(i)
    return out


CRC = _table()


def scramble(first: int, kind: int) -> bytes:
    """the eight bytes that a record's content is xored with, from its first byte and its type"""
    crc = (first + kind) & 0xFF
    for b in (0x123456789ABCDEF0 * first & (1 << 64) - 1).to_bytes(8, "little"):
        crc = CRC[(crc ^ b) & 0xFF] ^ crc >> 8
    return crc.to_bytes(8, "little")


def is_dji_log(head: bytes, size: int) -> bool:
    """no magic number in this format: the header must point to the right places and hold a known version"""
    if len(head) < 12 or size < 200:
        return False
    at, length, version, _ = struct.unpack_from("<QHBB", head)
    return 1 <= version <= 15 and (12 <= at <= size and (length == 0 or at + length <= size + 1) if version < 12 else 100 <= at <= size)


def ends_early(start: bytes, size: int) -> bool:
    """is this a DJI record whose end is missing? Its header then points past the end of the file, so its first records have to show what it is.
    start: at least the first 8,000 bytes"""
    if len(start) < 12 or size < 200:
        return False
    at, length, version, _ = struct.unpack_from("<QHBB", start)
    if not 1 <= version < 12 or not size - length < at < 1 << 32:
        return False
    return any(_six(start, p, version) for p in (12, 100))  # version 6 has begun at both


def _six(start: bytes, p: int, version: int) -> bool:
    """do six sound records follow each other from p on?"""
    for _ in range(6):
        if p + 2 > len(start):
            return False
        kind, n = start[p], start[p + 1]
        if not n or start[p + 2 + n : p + 3 + n] != b"\xff":
            return False
        if version >= 7:  # its last byte tells whether the length is right; the length has one byte, so 256 and more start over
            fits = lambda k: 1 < k < len(start) - p - 1 and start[p + 1 + k] ^ scramble(start[p + 2], kind)[(k - 2) % 8] == (start[p + 2] + kind) & 0xFF  # noqa: E731, B023
            n = next((k for k in (n, n + 256, n + 512, n + 768) if fits(k)), 0)
            if not n:
                return False
        p += n + 3
    return True


def read_dji(data: bytes, want=(OSD, RC, CUSTOM, *TEXT, APP_STICK, VIRTUAL)) -> dict:
    """{"version", "details": bytes, "records": [(type, content)] in the order of the file, "damaged": bytes that are no record}"""
    cut = not is_dji_log(data[:12], len(data))
    if cut and not ends_early(data[:8000], len(data)):
        raise NotReadable("this is not a DJI flight record")
    at, length, version, _ = struct.unpack_from("<QHBB", data)
    if version > 12:
        raise NotReadable(f"this DJI log is encrypted (version {version}). Only DJI hands out the key for it, so it can't be read here")
    begin, end = (12 if version < 6 else 100, min(at, len(data))) if version < 12 else (536, len(data))
    details = data[at:] if version < 12 else b""
    if version == 12:
        key = scramble(data[100], 0)
        details = bytes(x ^ key[i % 8] for i, x in enumerate(data[101:536]))
    keys: dict[tuple[int, int], bytes] = {}

    def key(first: int, kind: int) -> bytes:
        if (first, kind) not in keys:
            keys[first, kind] = scramble(first, kind)
        return keys[first, kind]

    def sound(kind: int, start: int, n: int) -> bool:
        """is the last byte of the content, unscrambled, the sum of the first and the type?"""
        if n < 2 or start + n > end:
            return False
        return data[start + n - 1] ^ key(data[start], kind)[(n - 2) % 8] == (data[start] + kind) & 0xFF

    def length_at(p: int) -> int | None:
        """how long the content of the record at p is; None when there is no record. The length has one byte, so 256 and more start over."""
        if p + 2 > end:
            return None
        kind, n = data[p], data[p + 1]
        if p + 2 + n >= end or data[p + 2 + n] != 0xFF or not n:
            return None
        if version < 7 or sound(kind, p + 2, n):
            return n
        return next((n + more for more in (256, 512, 768) if sound(kind, p + 2, n + more)), None)

    records, damaged, p, last = [], 0, begin, data.rfind(b"\xff\xd9", begin, end)
    while p < end:
        n = length_at(p)
        if n is None:
            if data[p : p + 3] == b"\xff\xd8\xff" or data[p : p + 5] == b"\x39\x30\xff\xd8\xff":  # a photo between the records
                q = data.find(b"\xff\xd9", p, end) if p <= last else -1  # no end of a photo behind here: not searched for again and again
                if q >= 0:
                    p = q + 2
                    continue
            damaged += 1
            p += 1
            continue
        kind, start = data[p], p + 2
        if kind in want:
            if version < 7:
                body = data[start : start + n]
            else:
                m = n - 2
                body = (int.from_bytes(data[start + 1 : start + 1 + m], "little") ^ int.from_bytes((key(data[start], kind) * (m // 8 + 1))[:m], "little")).to_bytes(m, "little")
            records.append((kind, body))
        p = start + n + 1
    return {"version": version, "details": details, "records": records, "damaged": damaged, "cut": cut}


PERSON, AUTO, OUTSIDE = "person", "auto", "outside"
MODES = {0: (PERSON, "Manual"), 1: (PERSON, "Attitude"), 2: (PERSON, "Attitude"), 3: (PERSON, "Attitude"), 4: (PERSON, "Hover"), 5: (PERSON, "GPS"), 6: (PERSON, "GPS"), 7: (PERSON, "Course lock"), 8: (PERSON, "Home lock"), 9: (AUTO, "Circle a point"),
         10: (AUTO, "Takeoff"), 11: (AUTO, "Takeoff"), 12: (AUTO, "Landing"), 13: (AUTO, "Landing"), 14: (AUTO, "Waypoints"), 15: (AUTO, "Return to home"), 16: (AUTO, "Fly to a point"), 17: (OUTSIDE, "Joystick in an app"), 18: (OUTSIDE, "Wristband"), 19: (PERSON, "Cinematic"),
         23: (PERSON, "Attitude"), 24: (AUTO, "Draw"), 25: (AUTO, "Follow me"), 26: (AUTO, "Track"), 27: (AUTO, "Fly to a point"), 28: (AUTO, "Panorama"), 29: (AUTO, "Farming"), 30: (PERSON, "FPV"), 31: (PERSON, "Sport"), 32: (PERSON, "Beginner"), 33: (AUTO, "Landing"),
         35: (PERSON, "Follow the terrain"), 36: (AUTO, "Palm control"), 37: (AUTO, "Short video"), 38: (PERSON, "Tripod"), 39: (AUTO, "Track"), 41: (AUTO, "Starting the motors"), 43: (PERSON, "Gentle"), 46: (AUTO, "Timelapse"), 50: (AUTO, "Circle a point"),
         51: (AUTO, "Track"), 52: (AUTO, "Landing"), 53: (PERSON, "Manual"), 54: (PERSON, "Normal"), 55: (PERSON, "Sport"), 58: (AUTO, "Short video")}
HOMING, LANDING = {15}, {12, 13, 33, 52}
# why it went home or landed: the drone writes the last reason down and keeps it, so it only counts when one of those modes begins
ITSELF = {**dict.fromkeys((1, 2, 3, 4), "the battery was low"), **dict.fromkeys((5, 6, 7, 28), "the battery's voltage was too low"), 15: "the radio signal was lost", 20: "an airport was near", 22: "home was too far for the battery", 29: "it protected itself",
          30: "a motor was blocked", 32: "the battery wasn't accepted", 33: "an obstacle was in its way", 34: "a motion sensor failed"}
BY_RADIO, BY_APP = {8, 9, 10, 11}, {12, 13, 14, 16, 17, 18, 23, 24, 31}
HOLDS_STILL = {5, 6, 31, 38, 43, 54, 55}  # a person flies, and with the sticks let go the drone brakes and hovers
SETTLED, TRAVELS, LONG = 4_000_000, 3.0, 5_000_000  # us the sticks have rested; m/s over the ground; us of it before it is said
LAUNCHES = {9, 10, 14, 16, 24}
KINDS = {1: "Inspire 1", 2: "Phantom 3 Standard", 3: "Phantom 3 Advanced", 4: "Phantom 3 Pro", 7: "Phantom 4", 9: "Inspire 1 Pro", 11: "Matrice 600", 12: "Phantom 3 4K", 13: "Mavic Pro", 15: "Inspire 1 Raw", 17: "Inspire 2", 24: "Phantom 4 Pro", 27: "Matrice 600 Pro",
         28: "Phantom 4 Advanced", 29: "Phantom 3 SE", 31: "Matrice 200", 33: "Matrice 210", 34: "Matrice 210 RTK", 38: "Mavic Air", 42: "Mavic 2", 44: "Phantom 4 Pro V2", 46: "Phantom 4 RTK", 58: "Mavic 2 Enterprise", 59: "Mavic Mini", 67: "Mavic Air 2"}


def middles(x: list) -> list:
    """the middle one of each five in a row. A series that only climbs comes back unchanged; a lone damaged value is replaced."""
    return [sorted(x[max(0, i - 2) : i + 3])[len(x[max(0, i - 2) : i + 3]) // 2] if 2 <= i < len(x) - 2 else v for i, v in enumerate(x)]


def flight_of(u: dict) -> dict:
    """osd: [(us, mode, reason, motors on, radio lost, going home, in the air, m, seconds flown, m/s over the ground)], sticks: [(us, roll, pitch, throttle, yaw)] of -1 to 1, tips: [(us, text)]
    The time is the app's clock: the record after each round of data has it."""
    osd, sticks, tips, wait, now, back, rounds = [], [], [], [], None, 0, []
    unit = 1000 if u["version"] > 2 else 1_000_000
    clocks = [struct.unpack_from("<q", b, 10)[0] * unit for k, b in u["records"] if k == CUSTOM and len(b) >= 18]
    clocks = [t for t in clocks if 1.26e15 < t < 4.1e15]  # 2010 to 2100
    usual = iter(middles(clocks))
    for kind, b in [*u["records"], (0, b"")]:
        if kind in (CUSTOM, 0):
            t = struct.unpack_from("<q", b, 10)[0] * unit if len(b) >= 18 else None
            if t is not None:
                if not 1.26e15 < t < 4.1e15:
                    t = None
                elif abs(t - next(usual)) > 2_000_000:  # one damaged clock would move all that follows
                    t = None
            if t is not None and now is not None and t < now:
                back += now - t > 1_000_000
                t = now
            now = t or now
            if now is None:
                continue
            for k, x in wait:
                if k == OSD and len(x) >= 44:
                    rounds.append((now, x))
                    osd.append((now, x[30] & 0x7F, x[37], bool(x[32] & 8), bool(x[30] & 0x80), x[32] >> 5, bool(x[32] & 4), struct.unpack_from("<h", x, 16)[0] / 10, struct.unpack_from("<H", x, 42)[0] / 10, math.hypot(*struct.unpack_from("<2h", x, 18)) / 10))
                elif k == RC and len(x) >= 8:
                    v = struct.unpack_from("<4H", x)
                    if all(300 <= a <= 1750 for a in v):  # 364 to 1684, 1024 in the middle
                        sticks.append((now, *((a - 1024) / 660 for a in v)))
                elif k in TEXT:
                    text = " ".join(x.split(b"\0")[0].decode("utf-8", "replace").replace("Tips__", "").replace("__", ": ").split())
                    if text and (not tips or tips[-1][1] != text):
                        tips.append((now, text))
            wait = []
        else:
            wait.append((kind, b))
    return {"osd": osd, "sticks": sticks, "tips": tips, "clock_back": back, "rounds": rounds}


def header_of(u: dict) -> dict:
    """what the app wrote about the whole flight at its end"""
    d, v = u["details"], u["version"]
    if v == 12:
        d = d[3:]
    if v < 3 or len(d) < 135 or struct.unpack_from("<i", d, 87)[0] != 12345 and v < 12:
        return {}
    # versions 1 and 2 count in other units and leave the height out
    lines, _, start = struct.unpack_from("<iiq", d, 83)
    far, ms, high = struct.unpack_from("<fif", d, 115)
    if not 0 <= ms < 86_400_000 or not abs(high) < 100_000:  # longer than a day: the summary itself is damaged
        return {}
    at = 277 if v <= 5 else 271
    return {"lines": lines, "start": start * 1000, "seconds": ms / 1000, "high": high, "kind": KINDS.get(d[at], "") if len(d) > at else ""}


CANT_SHOW = [
    "Who the person was, and how well they or the drone flew.",
    "What the drone did while the app had no contact with it. The drone keeps a log of its own, which isn't this file.",
    "Whether the file was edited by somebody who knows the format and kept its summary right. These logs aren't sealed.",
]


def coasted(osd, sticks) -> list[list]:
    """[from, to, mode, fastest]: it says that a person flew, nobody touched the sticks for seconds, and the drone travelled on.
    Real flights do that in the wind."""
    out, i, rest, run = [], 0, None, None
    for t, mode, _, motors, lost, _, air, _, _, speed in osd:
        while i < len(sticks) and sticks[i][0] <= t:
            still = max(map(abs, sticks[i][1:])) < 0.05
            rest = (sticks[i][0] if rest is None else rest) if still else None
            i += 1
        if mode in HOLDS_STILL and motors and air and not lost and rest is not None and t - rest > SETTLED and speed > TRAVELS:
            run = [t, t, mode, speed] if run is None else [run[0], t, mode, max(run[3], speed)]
            continue
        if run and run[1] - run[0] >= LONG:
            out.append(run)
        run = None
    return out + ([run] if run and run[1] - run[0] >= LONG else [])


def check_dji(path: str, data: bytes) -> dict:
    out = {"log": path, "sha256": hashlib.sha256(data).hexdigest(), "size": len(data), "format": "DJI"}
    try:
        u = read_dji(data)
        f, h = flight_of(u), header_of(u)
    except (NotReadable, struct.error, IndexError, OverflowError) as e:
        return {**out, "error": str(e)}
    osd, sticks = f["osd"], f["sticks"]
    jumps = rounds_missing(f["rounds"])
    if sum(p[1] != q[1] for p, q in zip(osd, osd[1:])) > MOST_CHANGES:
        return {**out, "error": too_restless(sum(p[1] != q[1] for p, q in zip(osd, osd[1:])))}
    if len(osd) < 2 or osd[-1][0] <= osd[0][0]:
        return {**out, "error": "the drone's mode is not in this log, so it can't show who was in control"}
    start, end = osd[0][0], osd[-1][0]
    seen = sorted({x[0] for x in osd} | {x[0] for x in sticks if start <= x[0] <= end})
    silent = [[a, b] for a, b in zip(seen, seen[1:]) if b - a > HOLE]
    who: dict[str, list] = {PERSON: [], AUTO: [], OUTSIDE: [], "unknown": []}
    time_in: dict[str, int] = {}
    title = lambda n: MODES[n][1] if n in MODES else f"mode {n}"
    changes, gone, on = [], [], []
    for i, x in enumerate(osd):
        to = osd[i + 1][0] if i + 1 < len(osd) else end
        if not changes or changes[-1][1] != x[1]:
            changes.append((x[0], x[1], x[2]))
        if x[3] and to > x[0]:
            who[MODES.get(x[1], ("unknown",))[0]].append([x[0], to])
            time_in[title(x[1])] = time_in.get(title(x[1]), 0) + to - x[0]
            on.append([x[0], to])
            if x[4]:
                gone.append([x[0], to])
    on, gone = merged(on), [x for x in merged(gone) if x[1] - x[0] >= 500_000]
    person, auto, outside, unknown = (without(merged(who[k]), silent) for k in (PERSON, AUTO, OUTSIDE, "unknown"))
    unknown = merged([*unknown, *_both(on, silent)])
    P, A, O, U = (_size(x) * 1000 for x in (person, auto, outside, unknown))
    flown, base = _size(on) * 1000, start * 1000
    at = lambda t: fmt_rel(t * 1000, base)
    when = lambda cuts: " ".join(f"{at(a)} to {at(b)}." for a, b in cuts[:6]) + (f" And {len(cuts) - 6} more." if len(cuts) > 6 else "")

    turns = []  # (time, from, to, reason that counts, or None)
    for (_, was, _), (t, now, why) in zip(changes, changes[1:]):
        begins = now in HOMING | LANDING and was not in HOMING | LANDING or now in (10, 11)
        turns.append((t, was, now, why if begins and why and (why in LAUNCHES) == (now in (10, 11)) else None))
    itself = [x for x in turns if x[3] in ITSELF]
    asked = [x for x in turns if x[2] in HOMING | LANDING and x[3] in BY_RADIO | BY_APP]

    # the app's summary at the end of the file against what is recorded
    count = max(sum(k == OSD for k, _ in u["records"]), sum(k == CUSTOM for k, _ in u["records"]))
    app = (end - start) / 1e6
    top = max((a for a, b in zip([x[7] for x in osd], middles([x[7] for x in osd])) if abs(a - b) < 5), default=0)
    belied, short = [], 0
    if h:
        if h["lines"] - count > max(20, count // 50):  # a poor radio link does that too, so it accuses nobody
            short = h["lines"] - count
        first, final = [x[0] for x in osd[:5]], [x[0] for x in osd[-5:]]  # several, so one damaged clock at either end accuses nobody
        if h["seconds"] and all(abs(h["seconds"] - (b - a) / 1e6) > max(3, app / 50) for a in first for b in final):
            belied.append(f"the summary says {h['seconds']:.0f} s and the recording lasts {app:.0f} s")
        if abs(h["high"] - top) > 1 and abs(h["high"] - max(middles([x[7] for x in osd]))) > 1:
            belied.append(f"the summary says that it went up to {h['high']:.1f} m and the recording {top:.1f} m")
        if all(abs(h["start"] - a) > 5_000_000 for a in first):
            belied.append("the summary and the recording start at different times")

    broken = belied if u["damaged"] > min(2000, len(data) / 200) else []  # damage does this too, so it accuses nobody; healthy logs have up to about 1,000 bytes
    if broken:
        belied = []

    by_app = not sticks and any(k in (APP_STICK, VIRTUAL) for k, _ in u["records"])
    drifted = [] if any(k in (APP_STICK, VIRTUAL) for k, _ in u["records"]) else [(a, b, title(n), fast) for a, b, n, fast in coasted(osd, sticks)]  # flown from a phone, the remote's sticks say nothing
    axes = [[(t, v[i]) for t, *v in sticks] for i in (0, 1, 3)]
    moved = [[s[i - 1][0], s[i][0]] for s in axes for i in range(1, len(s)) if s[i][0] - s[i - 1][0] <= PAUSE and abs(s[i][1] - s[i - 1][1]) > STEP and max(abs(s[i][1]), abs(s[i - 1][1])) > REACHED]
    nudged = []
    for a, b in _both(merged(moved), auto):
        if nudged and a - nudged[-1][1] <= PAUSE:
            nudged[-1][1] = b
        else:
            nudged.append([a, b])
    nudged = [x for x in nudged if x[1] - x[0] > 200_000]

    of = f"of the {fmt_dur(flown)} with the motors on"
    if not flown:
        head, sub = "The motors were never switched on in this log", "So nobody was in control of anything."
    elif U >= max(P, A, O):
        head, sub = f"Who was in control is unknown for {fmt_dur(U)} {of}", "The reasons are below."
    elif O >= max(P, A):
        head, sub = f"An app was in control for {fmt_dur(O)} {of}", "It sent the stick positions. This log can't say whether a person was behind them."
    elif P >= A:
        head, sub = f"A person was in control for {fmt_dur(P)} {of}", "That is the time in modes that a person flies in, hands on the stick or not." + (" No remote's sticks are in this log, only the app's: a person's fingers on the screen, or a program that sends stick positions. The log can't tell which." if by_app else "")
    else:
        head, sub = f"The drone flew by itself for {fmt_dur(A)} {of}", f"A person was in control for {fmt_dur(P)}." if P else "No person took over."
    before = f"{head}. {sub}"
    if flown and itself:
        t, was, now, why = itself[0]
        sub = f"{'At' if len(itself) == 1 else 'First at'} {at(t)}, from {title(was)} to {title(now)}. {head}. {sub}"
        head = f"The drone {'went home' if now in HOMING else 'landed'} by itself{'' if len(itself) == 1 else ', and changed the mode ' + str(len(itself)) + ' times'}: {ITSELF[why]}"
    elif flown and drifted:
        head, first = drift_head(drifted, at)
        sub = f"{first} {before}"
    last = osd[-1]
    cut_off = last[3] and last[6] and (last[7] > 20 or last[9] > 3)  # it lands with the motors on, near the ground and at rest
    if flown and cut_off:
        then = whose(MODES.get(last[1], ("unknown",))[0]).replace("the autopilot was in control", "the drone was flying itself").replace("another computer", "an app")
        head = f"The recording stops in the air, and {then}"
        sub = f"At {at(end)} it was {last[7]:.0f} m above its start, at {last[9]:.0f} m/s, in {title(last[1])}. The app may have lost contact or been closed, so this file can't show how the flight ended. {before}"
    if u["cut"]:
        if flown and not cut_off:
            head = f"{head}. The end of the file is missing"
        sub = f"{sub} The end of the file is missing, and with it the app's own summary: it stops at {at(end)}. A copy that wasn't finished looks like that, and so does a file that was cut."
    if belied:
        head, sub = "This log contradicts itself", f"The app writes a summary at the end of each log. Here {belied[0]}. Part of the recording may have been removed or changed."


    by = lambda r: f"by the drone, because {ITSELF[r]}" if r in ITSELF else "by a button or the sticks of the remote" if r in BY_RADIO else "by the app" if r in BY_APP else "who asked isn't recorded"
    rows = []
    if turns:
        rows.append(("Who changed the mode?", "The drone, too" if itself else "Reported by the drone", " ".join(f"{at(t)}: {title(w)} to {title(n)}{', ' + by(r) if r else ''}." for t, w, n, r in turns[:8]) + (f" And {len(turns) - 8} more." if len(turns) > 8 else "")))
    if drifted:
        rows.insert(0, drift_row(drifted, at))
    if gone:
        rows.append(("Was the radio signal lost?", f"Yes, for {fmt_dur(_size(gone) * 1000)}", when(gone) + " Reported by the drone. The remote couldn't steer it then."))
    said = [(t, s) for t, s in f["tips"] if start <= t <= end and s]
    if said:
        rows.append(("What did the app tell the pilot?", f"{len(said)} message{'s' if len(said) > 1 else ''}", " ".join(f"{at(t)}: {(s if len(s) <= 90 else s[:90].rsplit(' ', 1)[0] + ' (cut)').rstrip('.')}." for t, s in said[:6]) + (f" And {len(said) - 6} more." if len(said) > 6 else "")))
    rows += [
        ("Was the log changed after recording?", "It contradicts itself" if belied else "Can't tell", "DJI logs aren't sealed, so this one could have been edited." + (" " + "; ".join(belied)[0].upper() + "; ".join(belied)[1:] + "." if belied else f" {broken[0][0].upper()}{'; '.join(broken)[1:]}. But {u['damaged']:,} bytes of the file are damaged, and damage alone can do that." if broken else " The summary that the app wrote at the end fits the recording: its length, its height and its start." if h else "")),
        ("Is part of the flight missing?", f"Yes, {fmt_dur(_size(silent) * 1000)}" if silent else "Yes, the end" if u["cut"] else "Records are missing" if short or jumps else "Small pieces" if u["damaged"] > 100 else "No gap found",
         (("The file is shorter than its own header says. " if u["cut"] else "") + (when(silent) + " The app received nothing then; the drone may have flown on. " if silent else "") + ("".join(f"At {at(c['from'])} about {c['seconds']:.1f} s are gone, although the app's clock runs on: the drone's own count of its flight time and its position jump there. " for c in jumps[:4]) + ("" if short or not jumps else "A poor radio link can do that, and so can somebody who cuts a piece out. ")) + (f"The app's summary counts {h['lines']:,} rounds of data and the file holds {count:,}. A poor radio link can do that, and so can somebody who cuts a piece out. " if short else "") + (f"{u['damaged']:,} bytes of the file can't be read." if u["damaged"] > 100 else "")).strip() or "There is no silence longer than two seconds."),
        ("Which modes was it in?", "Reported by the drone", ", ".join(f"{n} {fmt_dur(t * 1000)}" for n, t in sorted(time_in.items(), key=lambda x: -x[1])[:8]) + "." if time_in else "None with the motors on."),
        ("Did somebody move the stick while the drone flew itself?", "Found" if nudged else "None found" if sticks else "Can't tell", when(nudged) + " In some of these modes the stick still steers a little, in others it does nothing." if nudged else "" if sticks else "No stick is in this log."),
    ]
    parts = [f"{w} {100 * n / flown:.0f}%" if n >= flown / 100 else f"{w} under 1%" for w, n in (("a person", P), ("the drone itself", A), ("an app", O), ("unknown", U)) if n] if flown else []
    ns = lambda cuts: [[a * 1000, b * 1000] for a, b in cuts]
    plain = {"split": f"Counted by time with the motors on: {', '.join(parts)}." if parts else "", "head": head, "sub": sub, "own": True, "total": max(1, end - start) * 1000, "start": base, "person": ns(person), "unknown": ns(merged([*unknown, *outside])),
             "silent": ns(silent), "off": ns(without([[start, end]], on)), "hidden": [], "rows": rows, "cant": CANT_SHOW, "sha": out["sha256"], "size": out["size"]}
    return {**out, "autopilot": f"DJI {h.get('kind', '')}".strip(), "motors_on_ns": flown, "person_ns": P, "autopilot_ns": A, "other_computer_ns": O, "unknown_ns": U, "contradictions": 2 * len(belied), "rounds_missing": [{"at_ns": c["from"] * 1000, "seconds": round(c["seconds"], 1)} for c in jumps], "simulated": False, "radio_garbled": [], "pushed_in_vain": [],
            "mode_changes": [[t * 1000, title(w), title(n), r] for t, w, n, r in turns], "changed_by_itself": len(itself), "asked_to_return": len(asked), "drifted": ns([x[:2] for x in drifted]), "stops_in_the_air": bool(cut_off), "not_whole": ["breaks_off"] if u["cut"] else [], "in_control_then": MODES.get(last[1], ("unknown",))[0] if cut_off else None, "radio_lost": ns(gone), "mode_refused": [], "height_against_stick": [], "stick_while_autopilot_flew": ns(nudged), "plain": plain}
