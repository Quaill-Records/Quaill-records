"""Flight logs of the ArduPilot autopilot (.bin), from drones, planes, rovers and boats: who was in control, and who changed the mode?

ArduPilot writes a reason next to every change of mode: the pilot's radio, the ground station, or the autopilot itself because of the
battery, the radio, the fence. That answers the question that people open these logs for: why did it do that? The log isn't sealed,
so this can't say whether it was edited. The file describes its own messages; the numbers of the modes and reasons are those of
https://ardupilot.org/copter/docs/logmessages.html and the project's public headers.
"""
from __future__ import annotations

import bisect
import hashlib
import math
import re
import struct

from .checks.closed import ARDUPILOT as PHYSICS, counted_out
from .checks.closed import answered, described, from_ardupilot, look
from .checks.inner import held_together, reported as fits_inside
from .checks.pasted import pasted, reported
from .checks.twins import agree, reported as agreed
from .findings import fmt_dur, fmt_rel
from .flight import ARDUPILOT, ASKED, BY_LINK, CLIMB, HOLE, MOST_CHANGES, PAUSE, REACHED, SIMULATED, STEP, WRONG, NotReadable, _both, garbled, held_note, held_row, joined, listened, near_noise, one_log, pushed, pushed_head, pushed_row, radio_row, too_restless, whose
from .plain import merged, without

CODES = {"a": "64s", "b": "b", "B": "B", "h": "h", "H": "H", "i": "i", "I": "I", "f": "f", "d": "d", "n": "4s", "N": "16s", "Z": "64s", "c": "h", "C": "H", "e": "i", "E": "I", "L": "i", "M": "B", "q": "q", "Q": "Q", "g": "e"}
WANT = {"MODE": {"ModeNum"}, "ARM": {"ArmState"}, "EV": {"Id"}, "ERR": {"Subsys", "ECode"}, "MSG": {"Message"}, "PARM": {"Name", "Value"}, "RCIN": {"C1"}, "CTUN": set(), "GPS": {"Status", "GWk", "GMS"}, "DSF": {"Dp"}, "IMU": {"GyrX", "AccX"}, "IMU2": {"GyrX", "AccX"}, "IMU3": {"GyrX", "AccX"}, "PSCD": set(), "AUXF": {"pos", "source"}, "GUIP": set(), "RCI2": {"OMask"}, "STAT": {"isFlying", "Armed"}, "POS": set()}  # and the time, or it isn't used
PERSON, AUTO, OUTSIDE = "person", "auto", "outside"
# {vehicle: {number: (who flies in it, name)}}
MODES = {
    "copter": {0: (PERSON, "Stabilize"), 1: (PERSON, "Acro"), 2: (PERSON, "Altitude hold"), 3: (AUTO, "Auto"), 4: (OUTSIDE, "Guided"), 5: (PERSON, "Loiter"), 6: (AUTO, "Return to launch"), 7: (AUTO, "Circle"), 9: (AUTO, "Land"),
               11: (PERSON, "Drift"), 13: (PERSON, "Sport"), 14: (AUTO, "Flip"), 15: (AUTO, "Autotune"), 16: (PERSON, "Position hold"), 17: (AUTO, "Brake"), 18: (AUTO, "Throw"), 19: (AUTO, "Avoid other aircraft"), 20: (OUTSIDE, "Guided without GPS"),
               21: (AUTO, "Smart return"), 22: (PERSON, "Flow hold"), 23: (AUTO, "Follow"), 24: (PERSON, "Zigzag"), 25: (AUTO, "System identification"), 26: (AUTO, "Autorotate"), 27: (AUTO, "Auto return"), 28: (PERSON, "Turtle")},
    "plane": {0: (PERSON, "Manual"), 1: (AUTO, "Circle"), 2: (PERSON, "Stabilize"), 3: (PERSON, "Training"), 4: (PERSON, "Acro"), 5: (PERSON, "Fly by wire A"), 6: (PERSON, "Fly by wire B"), 7: (PERSON, "Cruise"), 8: (PERSON, "Autotune"), 10: (AUTO, "Auto"),
              11: (AUTO, "Return to launch"), 12: (AUTO, "Loiter"), 13: (AUTO, "Takeoff"), 14: (AUTO, "Avoid other aircraft"), 15: (OUTSIDE, "Guided"), 17: (PERSON, "Q stabilize"), 18: (PERSON, "Q hover"), 19: (PERSON, "Q loiter"), 20: (AUTO, "Q land"),
              21: (AUTO, "Q return"), 22: (AUTO, "Q autotune"), 23: (PERSON, "Q acro"), 24: (AUTO, "Thermal"), 25: (AUTO, "Loiter down to Q land"), 26: (AUTO, "Autoland")},
    "rover": {0: (PERSON, "Manual"), 1: (PERSON, "Acro"), 3: (PERSON, "Steering"), 4: (AUTO, "Hold"), 5: (AUTO, "Loiter"), 6: (AUTO, "Follow"), 7: (PERSON, "Simple"), 8: (AUTO, "Dock"), 9: (AUTO, "Circle"), 10: (AUTO, "Auto"), 11: (AUTO, "Return to launch"),
              12: (AUTO, "Smart return"), 15: (OUTSIDE, "Guided")},
    "sub": {0: (PERSON, "Stabilize"), 1: (PERSON, "Acro"), 2: (PERSON, "Depth hold"), 3: (AUTO, "Auto"), 4: (OUTSIDE, "Guided"), 7: (AUTO, "Circle"), 9: (AUTO, "Surface"), 16: (PERSON, "Position hold"), 19: (PERSON, "Manual"), 20: (AUTO, "Motor detection"), 21: (PERSON, "Follow the sea floor")},
}
THROTTLE_BY_HAND = {0, 1}  # copter: here the height controller is never logged (its messages, PSCD, exist since version 4.1)
HOLDS_HEIGHT = {2, 3, 5, 6, 9, 16, 17, 21}  # copter: here it works all the time in the air
GUIDED_TOO = {3, 4, 18, 19, 20, 23, 27}  # copter: only these modes can log GUIP, where another computer or the mission says to go
STEERS_ALONG = {1, 2}  # plane: the settings of STICK_MIXING with which the stick still steers while the autopilot flies
NAMED = {"RTL": "Return to launch", "LAND": "Land", "CIRCLE": "Circle", "QRTL": "Q return", "QLAND": "Q land", "SMARTRTL": "Smart return", "SMART_RTL": "Smart return", "BRAKE": "Brake"}
AROUND = 700_000  # us around a change of mode that say nothing
CLIMB_MODES = {2, 5, 16}  # copter: the throttle stick asks for a climb speed
PILOT, STATION = {1, 18, 42}, {2}  # 18 and 42: two other ways for a radio to ask
SWITCH = 53  # some switch or button; the log's own list of those (AUXF) says whose
SWITCHES = {0: "a switch on the pilot's radio", 1: "a switch on the pilot's radio", 2: "a button on the aircraft", 3: "the ground station or an app", 4: "a step of its mission", 5: "a script on board"}
OTHERS = {8: "a mission that had ended", 32: "a script on board", 52: "another computer on board"}
NEWEST = 55  # the highest reason in ArduPilot's list, December 2026: a later one isn't guessed at
ITSELF = {3: "the radio signal was lost", 4: "the battery was low", 5: "the ground station's signal was lost", 6: "it no longer trusted its position", 7: "the GPS position was bad", 9: "the pilot pushed the throttle to leave the landing", 10: "it reached the fence",
          11: "it had no terrain data", 14: "another aircraft or an obstacle was near", 17: "its flight was terminated", 19: "it had crashed or lost control", 23: "the change between hover and forward flight failed", 24: "the takeoff failed", 25: "something had failed",
          28: "its depth reading was bad", 29: "water got in", 33: "the chosen mode couldn't be flown", 50: "it had lost its position", 51: "the takeoff failed"}
SETTLE = 1_000_000  # us: the first mode is written a moment after the log begins
SAFE_NUMBERS = 8  # above this, versions before 4.0 used the numbers for other reasons
ERRORS = {3: "compass unhealthy", 5: "radio signal lost", 6: "battery low", 8: "ground station lost", 9: "fence reached", 12: "crash or loss of control", 16: "position estimate bad", 17: "position estimate failed", 21: "terrain data missing", 24: "position estimate moved to other sensors", 23: "terrain data missing", 25: "thrust lost", 27: "water inside", 29: "too much vibration for the height reading", 31: "position lost"}
CRASH = 12
NO_MODE = 10  # the subsystem that reports a mode it couldn't enter; the code is that mode's number
CANT_SHOW = [
    "Who the person was, and how well they or the software flew.",
    "What happened while the log was off. It usually starts when the motors do.",
    "Whether a number in it was changed. ArduPilot logs aren't sealed.",
]


def _text(b: bytes) -> str:
    return b.split(b"\0")[0].decode("utf-8", "replace")


def read_bin(data: bytes, want: dict[str, set[str]]) -> dict:
    """{"rows": {message: [{field: value}]}, "seen": time in us of each message, in order, "damaged": bytes that are no message}"""
    if data[:8] != ARDUPILOT:
        raise NotReadable("this is not an ArduPilot log")
    kinds: dict[int, tuple] = {128: (89, "FMT", struct.Struct("<BB4s16s64s"), ("Type", "Length", "Name", "Format", "Columns"), None, False)}
    rows: dict[str, list] = {}
    seen: list[int] = []
    p, end, damaged, last = 0, len(data), 0, 0
    clock = struct.Struct("<Q")
    while p + 3 <= end:
        k = kinds.get(data[p + 2]) if data[p] == 0xA3 and data[p + 1] == 0x95 else None
        if k is None:
            q = data.find(b"\xa3\x95", p + 1)
            q = end if q < 0 else q
            damaged += q - p
            p = q
            continue
        size, name, form, cols, at, keep = k
        if p + size > end:
            damaged += end - p
            break
        if name == "FMT":
            t, length, n, f, c = form.unpack_from(data, p + 3)
            n, f, c = _text(n), _text(f), tuple(x.strip() for x in _text(c).split(","))
            if length < 3:
                raise NotReadable("the log describes a message without a size")
            if t != 128:
                fits = all(x in CODES for x in f) and len(f) == len(c)
                s = struct.Struct("<" + "".join(CODES[x] for x in f)) if fits else None
                ok = s is not None and s.size == length - 3 and all((x in "anNZ") == (y in ("Name", "Message")) for x, y in zip(f, c) if n in want)  # else a damaged description
                kinds[t] = (length, n, s, c, 3 if ok and f[:1] == "Q" and c[0] == "TimeUS" else None, ok and n in want and {"TimeUS", *want[n]} <= set(c))
        else:
            if at is not None:
                now = clock.unpack_from(data, p + 3)[0]
                if last <= now < last + 86_400_000_000 or not seen:  # a damaged byte must not make a day's gap
                    if now - last > 50_000 or not seen:
                        seen.append(now)
                        last = now
            if keep:
                row = {a: _text(v) if isinstance(v, bytes) else v for a, v in zip(cols, form.unpack_from(data, p + 3))}
                if name == "DSF":
                    row |= {"at": p, "size": size}
                rows.setdefault(name, []).append(row)
        p += size
    return {"rows": rows, "seen": seen, "damaged": damaged}


def recounted(dsf: list[dict]) -> dict | None:
    """The recorder writes down, about once a second, how many bytes it wrote since it last did. Does the file still have as many between
    those notes? {"notes": how many were held against the file, "less": [(from, to, bytes)], "more": [...]}, times in us, or None without them.
    Notes that the recorder skipped leave more bytes than stated after two or three times the usual pause, so there more bytes prove nothing ("bare"). After an odd pause they do.
    A value changed in place, or a cut by somebody who corrects the notes too, isn't found."""
    v = [x for x in dsf if isinstance(x.get("Bytes"), int)]
    if len(v) < 3 or not any(x["Bytes"] for x in v):
        return None
    usual = sorted(b["TimeUS"] - a["TimeUS"] for a, b in zip(v, v[1:]))[len(v) // 2 - 1]
    off = lambda r: abs(r - round(r))  # noqa: E731
    pace = [(b["TimeUS"] - a["TimeUS"]) / usual for a, b in zip(v, v[1:])] if usual > 0 else []
    even = bool(pace) and sorted(map(off, pace))[len(pace) * 19 // 20] < 0.05  # the notes come like clockwork: one that is lost leaves whole seconds
    less, more, bare = [], [], []
    if (d := v[0]["at"] - v[0]["Bytes"]) < 0:
        less.append((0, v[0]["TimeUS"], -d))
    for a, b in zip(v, v[1:]):
        d = b["at"] - a["at"] - a["size"] - b["Bytes"]
        if d < 0:
            less.append((a["TimeUS"], b["TimeUS"], -d))
        elif d > 0 and (0 <= (t := b["TimeUS"] - a["TimeUS"]) < 1.5 * usual or even and t < 5 * usual and off(t / usual) > 0.1):
            more.append((a["TimeUS"], b["TimeUS"], d))
        elif d:
            bare.append((a["TimeUS"], b["TimeUS"]))  # a full buffer drops the note like any other message, and the count of that second with it
    return {"notes": len(v), "less": less, "more": more, "bare": bare, "times": [x["TimeUS"] for x in v]}


def _sensors(rows: dict) -> dict:
    """for checks/twins.py. Old logs keep every sensor in a message of its own, newer ones say in "I" which one it is"""
    each: dict[int, list[dict]] = {}
    for i, name in enumerate(("IMU", "IMU2", "IMU3")):
        for r in rows.get(name, []):
            each.setdefault(i or r.get("I", 0), []).append(r)
    take = lambda names, unit: {i: [(r["TimeUS"], *(r[n] * unit for n in names)) for r in v if all(isinstance(r.get(n), float) for n in names)] for i, v in each.items()}  # noqa: E731
    return {"gyroscope": take(("GyrX", "GyrY", "GyrZ"), math.degrees(1)), "accelerometer": take(("AccX", "AccY", "AccZ"), 1.0)}


BESIDE, FAST = 4, 500  # messages next to a note, and how often a second their kind must come


def missed(data: bytes, dsf: list[dict], more: list[tuple]) -> list[tuple]:
    """Which of the surpluses could the recorder have made itself? It writes its note and only then sets its count to zero, without a lock. What another
    part of the autopilot writes in between is in the file and in no count. That is a message or a few right beside the note, of a kind that comes
    hundreds of times a second, as raw readings of the gyroscope do. Everything else stays a surplus, and so does whatever says who was in control."""
    if not more or len(dsf) < 2:
        return []
    size, name, often, beside = {128: 89}, {128: "FMT"}, {}, {}
    p, end, last, after = 0, len(data), [], []
    while p + 3 <= end:
        t = data[p + 2]
        n = size.get(t) if data[p] == 0xA3 and data[p + 1] == 0x95 else None
        if n is None:
            q = data.find(b"\xa3\x95", p + 1)
            p, last, after = end if q < 0 else q, [], []
            continue
        if p + n > end:
            break
        if t == 128 and data[p + 4] >= 3:
            size[data[p + 3]], name[data[p + 3]] = data[p + 4], _text(data[p + 5:p + 9])
        often[t] = often.get(t, 0) + 1
        if name[t] == "DSF":
            after = []
            beside[p] = (last[::-1], after)
            last = []
        else:
            if len(after) < BESIDE:
                after.append(t)
            last = [*last[1 - BESIDE:], t]
        p += n
    took = (dsf[-1]["TimeUS"] - dsf[0]["TimeUS"]) / 1e6
    fast = lambda t: name[t] not in WANT and took > 0 and often[t] / took >= FAST  # noqa: E731

    def sums(kinds):
        out = [0]
        for t in kinds:
            if not fast(t):
                break
            out.append(out[-1] + size[t])
        return out
    where = {(a["TimeUS"], b["TimeUS"]): (a["at"], b["at"]) for a, b in zip(dsf, dsf[1:])}
    out = []
    for a, b, n in more:
        x, y = where.get((a, b), (None, None))
        if x in beside and y in beside and any(i + j == n for i in sums(beside[x][1]) for j in sums(beside[y][0])):
            out.append((a, b, n))
    return out


def _vehicle(texts) -> tuple[str | None, str]:
    for x in texts:
        if m := re.search(r"\b(ArduCopter|APM:Copter|ArduPlane|APM:Plane|ArduRover|APM:Rover|Rover|ArduSub|Blimp|AntennaTracker)\b\s*V?([\d.]+)?", x):
            kind = next((k for k in MODES if k in m[1].lower()), None)
            return kind, f"{m[1]} {m[2] or ''}".strip()
    return None, ""


def _armed(rows, start: int, end: int) -> list[list[int]] | None:
    marks = [(x["TimeUS"], bool(x["ArmState"])) for x in rows.get("ARM", [])] or [(x["TimeUS"], x["Id"] == 10) for x in rows.get("EV", []) if x["Id"] in (10, 11)] or [(x["TimeUS"], bool(x["Armed"])) for x in rows.get("STAT", [])]  # planes repeat it all the time
    if not marks:
        return None
    out, since = [], None if marks[0][1] else start  # a log can start with the motors on
    for t, on in sorted(marks):
        if on and since is None:
            since = t
        elif not on and since is not None:
            out.append([since, t])
            since = None
    if since is not None:
        out.append([since, end])
    return [x for x in out if x[1] > x[0]]


def _channel(rows, param: dict, which: str, usual: int, mid: bool):
    """[(time in us, -1 to 1)] of one stick, as the autopilot scales it"""
    n = int(param.get(f"RCMAP_{which}", usual))
    lo, hi, rest = (param.get(f"RC{n}_{x}", y) for x, y in (("MIN", 1100), ("MAX", 1900), ("TRIM", 1500)))
    if mid:
        rest = (lo + hi) / 2
    turn = -1 if param.get(f"RC{n}_REVERSED", param.get(f"RC{n}_REV", 0)) in (1 if f"RC{n}_REVERSED" in param else -1,) else 1
    out = []
    for x in rows.get("RCIN", []):
        v = x.get(f"C{n}")
        if v and 800 < v < 2200:
            out.append((x["TimeUS"], turn * max(-1.0, min(1.0, (v - rest) / max(1, hi - rest if v > rest else rest - lo)))))
    return out


def _hands(sticks) -> list[list[int]]:
    out: list[list[int]] = []
    for s in sticks:
        for (_, a), (t, b) in zip(s, s[1:]):
            if abs(b - a) > STEP and abs(b) > REACHED:
                out.append([t - 1, t])
    out.sort()
    joined: list[list[int]] = []
    for a, b in out:
        if joined and a - joined[-1][1] <= PAUSE:
            joined[-1][1] = max(b, joined[-1][1])
        else:
            joined.append([a, b])
    return joined


def _against(stick, climb, inside) -> list[list]:
    """[from, to, was it told to climb]: the height went the other way than the throttle stick said, by the log's own estimate"""
    ct, out = [x[0] for x in climb], []
    for t, x in stick:
        i = bisect.bisect_right(ct, t) - 1
        if abs(x) < ASKED or i < 0 or t - ct[i] > PAUSE or not any(a <= t < b for a, b in inside) or climb[i][1] * x > -CLIMB * abs(x):
            continue
        if out and t - out[-1][1] <= PAUSE and out[-1][2] == (x > 0):
            out[-1][1] = t
        else:
            out.append([t, t, x > 0])
    return [x for x in out if x[1] - x[0] >= WRONG]


def _belied(spans, controller, airborne, on) -> list[list]:
    """[from, to, mode, was the height controller at work]: where the record of the mode doesn't fit what the height controller did.
    The mode is one message; this controller is written ten times a second by another part of the autopilot."""
    out, quiet, works = [], [], False
    for a, b, n in spans:
        a, b = a + AROUND, b - AROUND
        if b - a < 500_000:
            continue
        if n in THROTTLE_BY_HAND:
            i, j = bisect.bisect_left(controller, a), bisect.bisect_right(controller, b)
            if j - i >= 3:
                out.append([controller[i], controller[j - 1], n, True])
        elif n in HOLDS_HEIGHT or n == 4:
            for c, d in _cut(_cut([[a, b]], airborne), on):
                there = controller[bisect.bisect_left(controller, c) : bisect.bisect_right(controller, d)]
                works |= len(there) > 10
                if d - c >= 800_000 and not there and n in HOLDS_HEIGHT:
                    quiet.append([c, d, n, False])
    return sorted(out + (quiet if works else []))  # silence counts only in a log that shows the controller at work elsewhere


def _sent(spans, sent) -> list[list]:
    """[from, to, mode, how many]: another computer's orders where to go, in a mode in which the autopilot takes none"""
    out = []
    for a, b, n in spans:
        i, j = bisect.bisect_left(sent, a + AROUND), bisect.bisect_right(sent, b - AROUND)
        if j - i >= 3 and n not in GUIDED_TOO:
            out.append([sent[i], sent[j - 1], n, j - i])
    return out


def _unlike(texts, changes, title) -> list[tuple]:
    """[(time, text, what the record of the mode says)]: the autopilot writes "RC Long Failsafe On: RTL" or "EKF Failsafe: changed to LAND Mode"
    right after it changed the mode. Does the record beside it give that mode, and not the pilot or the ground as the one who asked?"""
    out = []
    for t, x in texts:
        m = re.search(r"Failsafe(?: On)?: (?:(?:switched|changed) to )?([A-Z_]+)\b", x)
        if not m or m[1] not in NAMED:
            continue
        near = [c for c in changes if abs(c["TimeUS"] - t) < 300_000]
        before = [c for c in changes if c["TimeUS"] <= t][-1:]
        if not any(title(c["ModeNum"]) == NAMED[m[1]] for c in near + before):
            out.append((t, x, f"has {title((near or before)[-1]['ModeNum'])}" if near or before else "has no mode"))
        elif (near := [c for c in near if title(c["ModeNum"]) == NAMED[m[1]]]) and all(c.get("Rsn") in PILOT | STATION for c in near):
            out.append((t, x, f"says that {'the ground station' if near[-1]['Rsn'] in STATION else 'the pilot'} asked for {title(near[-1]['ModeNum'])}"))
    return out


def _size(cuts) -> int:
    return sum(b - a for a, b in cuts)


def _cut(cuts, inside) -> list[list[int]]:
    return _both(cuts, inside)


def _utc(gps) -> int:
    """ns to add to the log's own clock, from the first good GPS time; GPS runs 18 s ahead of UTC"""
    for x in gps:
        if x.get("Status", 0) >= 3 and x.get("GWk", 0) > 1800:
            return (315_964_800 + x["GWk"] * 604_800 - 18) * 10**9 + x["GMS"] * 10**6 - x["TimeUS"] * 1000
    return 0


def check_ardupilot(path: str, data: bytes) -> dict:
    """the same answer as flight.check_flight gives for PX4. Times are in ns."""
    out = {"log": path, "sha256": hashlib.sha256(data).hexdigest(), "size": len(data), "format": "ArduPilot"}
    data, more = one_log(data, ARDUPILOT)
    try:
        u = read_bin(data, WANT)
    except (NotReadable, struct.error) as e:
        return {**out, "error": str(e)}
    rows = u["rows"]
    kind, version = _vehicle(x.get("Message", "") for x in rows.get("MSG", []))
    changes = [x for x in rows.get("MODE", [])]
    if not rows and b"TimeMS" in data[:40_000]:
        return {**out, "error": "this log is from 2014 or before, in a form that this reader doesn't know"}
    if not kind:
        return {**out, "error": "the log doesn't say what kind of vehicle this is, so its modes can't be read" if rows else "nothing in it can be read"}
    if not changes or not u["seen"]:
        return {**out, "error": "the autopilot's mode is not in this log, so it can't show who was in control"}
    if (n := sum(p["ModeNum"] != q["ModeNum"] for p, q in zip(changes, changes[1:]))) > MOST_CHANGES:
        return {**out, "error": too_restless(n)}
    old = float((re.search(r"(\d+\.\d+)", version) or ["", "4.0"])[1]) < 4.0
    start, end = u["seen"][0], u["seen"][-1]
    base = start * 1000
    changes.sort(key=lambda x: x["TimeUS"])
    names = MODES[kind]
    title = lambda n: names[n][1] if n in names else f"mode {n}"
    known = _armed(rows, start, end)
    on = [[start, end]] if known is None else known
    on_words = "in the log" if known is None else "with the motors on"
    quiet = [[a, b] for a, b in zip(u["seen"], u["seen"][1:]) if b - a > HOLE]
    silent = merged(quiet)  # one stray message doesn't end a pause
    who: dict[str, list] = {PERSON: [], AUTO: [], OUTSIDE: [], "unknown": []}
    time_in: dict[str, int] = {}
    spans = []
    for i, x in enumerate(changes):
        a, b = x["TimeUS"] if i or x["TimeUS"] > start + SETTLE else start, changes[i + 1]["TimeUS"] if i + 1 < len(changes) else end
        spans.append([a, b, x["ModeNum"]])
        for c in _cut([[a, b]], on):
            who[names.get(x["ModeNum"], ("unknown",))[0]].append(c)
            time_in[title(x["ModeNum"])] = time_in.get(title(x["ModeNum"]), 0) + c[1] - c[0]
    if changes[0]["TimeUS"] > start + SETTLE:
        who["unknown"] += _cut([[start, changes[0]["TimeUS"]]], on)
    person, auto, outside, unknown = (without(merged(who[k]), silent) for k in (PERSON, AUTO, OUTSIDE, "unknown"))
    unknown = merged([*unknown, *_cut(on, silent)])
    P, A, O, U = (_size(x) * 1000 for x in (person, auto, outside, unknown))
    flown = _size(on) * 1000

    reason = lambda x: x.get("Rsn") if x.get("Rsn") is not None and (x["Rsn"] <= SAFE_NUMBERS or not old) else None
    flying = lambda t: any(a <= t <= b for a, b in on)
    turns = [(x["TimeUS"], p["ModeNum"], x["ModeNum"], reason(x)) for p, x in zip(changes, changes[1:]) if x["ModeNum"] != p["ModeNum"] and flying(x["TimeUS"])]
    itself = [x for x in turns if x[3] in ITSELF and x[3] != 9]

    def flipped(t: int) -> str:
        """whose switch set the mode at that time"""
        near = [x for x in rows.get("AUXF", []) if x["pos"] == 2 and abs(x["TimeUS"] - t) < 100_000]
        return SWITCHES.get(min(near, key=lambda x: abs(x["TimeUS"] - t))["source"], "a switch") if near else "a switch, most likely on the pilot's radio"

    denied = [(x["TimeUS"], x["ECode"]) for x in rows.get("ERR", []) if x.get("Subsys") == NO_MODE and kind == "copter" and flying(x["TimeUS"])]
    param = {x.get("Name"): x.get("Value") for x in rows.get("PARM", [])}
    sticks = [_channel(rows, param, w, n, False) for w, n in (("ROLL", 1), ("PITCH", 2), ("YAW", 4))]
    noise = [t for t in garbled([(x["TimeUS"], [x.get(f"C{i}") for i in range(1, 15)]) for x in rows.get("RCIN", [])]) if flying(t)]
    itself_flies = merged([*auto, *outside])
    shoved, beside = pushed(sticks, auto, noise), pushed(sticks, outside, noise)
    nudged = [x for x in _cut(without(_hands(sticks), near_noise(noise)), itself_flies) if x[1] - x[0] > 200_000] or merged([*shoved, *beside])
    heard = listened([t for t, _ in max(sticks, key=len)], itself_flies)
    steers = kind == "plane" and param.get("STICK_MIXING") in STEERS_ALONG
    against, asked = [], []
    if kind == "copter":
        hover = _cut([x[:2] for x in spans if x[2] in CLIMB_MODES], on)
        heights = [(x["TimeUS"], x["CRt"] / 100) for x in rows.get("CTUN", []) if isinstance(x.get("CRt"), (int, float)) and math.isfinite(x["CRt"])]
        asked = [(x["TimeUS"], x["DCRt"] / 100) for x in rows.get("CTUN", []) if isinstance(x.get("DCRt"), (int, float)) and math.isfinite(x["DCRt"])]
        against = _against(_channel(rows, param, "THROTTLE", 3, True), heights, hover)

    belied = []
    if kind == "copter" and (controller := [x["TimeUS"] for x in rows.get("PSCD", [])]):
        ups = [(x["TimeUS"], x["Id"]) for x in rows.get("EV", []) if x["Id"] in (18, 28)]  # landed, not landed
        airborne = [[t, ups[i + 1][0] if i + 1 < len(ups) else end] for i, (t, k) in enumerate(ups) if k == 28]
        belied = _belied(spans, controller, airborne, on)

    sent = _sent(spans, sorted(x["TimeUS"] for x in rows.get("GUIP", []))) if kind == "copter" else []
    unlike = _unlike([(x["TimeUS"], x.get("Message", "")) for x in rows.get("MSG", [])], changes, title) if not old else []

    def passed(a, b, up):
        v = [x for t, x in asked if a <= t <= b]
        same = sum((x > 0) == up and abs(x) > 0.1 for x in v)
        if len(v) < 5:
            return ""
        if same > 0.8 * len(v):
            return " The autopilot passed the order on, and the aircraft didn't follow: the motors, the battery, the wind, or the height estimate itself could be why."
        return " The autopilot itself asked for something else than the stick." if same < 0.2 * len(v) else ""

    when = lambda cuts: " ".join(f"{fmt_rel(a * 1000, base)} to {fmt_rel(b * 1000, base)}." for a, b in cuts[:6]) + (f" And {len(cuts) - 6} more." if len(cuts) > 6 else "")
    at = lambda t: fmt_rel(max(t, start) * 1000, base)
    of = f"of the {fmt_dur(flown)} {on_words}"
    first_four = sum(1 << int(param.get(f"RCMAP_{w}", n)) - 1 for w, n in (("ROLL", 1), ("PITCH", 2), ("THROTTLE", 3), ("YAW", 4)) if 1 <= param.get(f"RCMAP_{w}", n) <= 16)
    masks = [(x["TimeUS"], x["OMask"]) for x in rows.get("RCI2", []) if flying(x["TimeUS"])]
    linked = [t for t, m in masks if m]  # some channel then came over the data link, in place of the radio
    by_link = sum(bool(m & first_four) for _, m in masks) * 2 > len(masks)
    if not flown:
        head, sub = "The motors were never switched on in this log", "So nobody was in control of anything."
    elif U >= max(P, A, O):
        head, sub = f"Who was in control is unknown for {fmt_dur(U)} {of}", "The reasons are below."
    elif O >= max(P, A):
        head, sub = f"Another computer was in control for {fmt_dur(O)} {of}", "The autopilot took its commands from outside. This log can't say whether a person was behind that computer."
    elif P >= A:
        head, sub = f"A person was in control for {fmt_dur(P)} {of}", "That is the time in modes that a person flies or drives in, hands on the stick or not." + (BY_LINK if by_link else "")
    else:
        head, sub = f"The autopilot was in control for {fmt_dur(A)} {of}", f"A person was for {fmt_dur(P)}." if P else "No person took over."
    ups = [x["Id"] for x in rows.get("EV", []) if x["Id"] in (18, 28)]
    cut_off = bool(kind == "copter" and (known is None or known and known[-1][1] >= end) and ups and ups[-1] == 28)  # after a landing it writes 18 and switches the motors off
    late = lambda name, field: max((x.get(field) or 0 for x in rows.get(name, [])[-3:] if end - x["TimeUS"] < HOLE), default=0)  # noqa: E731
    # isFlying alone isn't enough: it is still set for a moment after the wheels are down
    if kind == "plane" and late("STAT", "isFlying") and late("STAT", "Armed") and (late("GPS", "Spd") > 5 or late("POS", "RelHomeAlt") > 5) and on and on[-1][1] >= end:
        cut_off = True
    if cut_off and flown:
        head, sub = f"The recording stops in the air, and {whose(names.get(spans[-1][2], ('unknown',))[0])}", f"At {at(end)}, in {title(spans[-1][2])}. No landing is in the log, so it can't show how the flight ended. {head}. {sub}"
    crash = next((x["TimeUS"] for x in rows.get("ERR", []) if x["Subsys"] == CRASH and x["ECode"] and flying(x["TimeUS"])), None)
    held = next(((a, n) for a, b, n in reversed(spans) if crash is not None and a < crash), None)  # the mode just before: the report may switch it
    if held:  # who was in control when it happened?
        a, n = held
        since = [[x for t, x in s if a <= t <= crash] for s in [*sticks, _channel(rows, param, "THROTTLE", 3, True)]]
        moved = "" if not all(map(len, since)) else " The sticks moved in that time." if any(max(s) - min(s) > 2 * STEP for s in since) else f" The sticks didn't move in that time{', and the throttle stick was all the way down' if max(since[3]) < -0.95 else ''}."
        sub = f"At {at(crash)}, in {title(n)}, since {at(a)}.{moved} That is what it reported; it can be wrong, and it doesn't show the cause. {head}. {sub}"
        head = f"The autopilot reported a crash or loss of control, and {whose(names.get(n, ('',))[0])}"
    elif flown and not cut_off and (itself or denied or shoved or against):  # what somebody opens the log for
        sub = f"{head}. {sub}"
        if itself:
            t, was, now, why = itself[0]
            head = f"The autopilot changed the mode by itself{'' if len(itself) == 1 else f' {len(itself)} times'}: {ITSELF[why]}"
            sub = f"{'At' if len(itself) == 1 else 'First at'} {at(t)}, from {title(was)} to {title(now)}. {sub}"
        elif denied:
            head = f"The autopilot refused a mode {'once' if len(denied) == 1 else f'{len(denied)} times'}"
            sub = f"{'At' if len(denied) == 1 else 'First at'} {at(denied[0][0])}: {title(denied[0][1])} was asked for. {sub}"
        elif shoved:
            head, first = pushed_head(shoved, at, person, steers)
            sub = f"{first} {sub}"
        else:
            a, b, up = max(against, key=lambda x: x[1] - x[0])
            same = [x[:2] for x in against if x[2] == up]
            head = f"The height went {'down' if up else 'up'} while the stick said {'up' if up else 'down'}, for {fmt_dur(_size(same) * 1000)}{'' if len(same) == 1 else ' in all'}"
            sub = f"{'From' if len(same) == 1 else 'The longest time from'} {at(a)} to {at(b)}, by the log's own estimate of the height.{passed(a, b, up)} {sub}"
    if known is None and not cut_off:
        head, sub = "This log doesn't say whether the motors were ever on", f"So the whole log is counted. {head}. {sub}"
    table = []
    if turns:
        over = lambda t: (i := bisect.bisect_left(linked, t - 1_000_000)) < len(linked) and linked[i] <= t + 1_000_000  # noqa: E731
        by = lambda t, r: ("a stick or switch, or a program, over the data link, or the pilot's radio" if over(t) else "the pilot's radio") if r in PILOT else "the ground station or an app" if r in STATION else flipped(t) if r == SWITCH else f"the autopilot, because {ITSELF[r]}" if r in ITSELF else OTHERS[r] if r in OTHERS else "a step of the flight itself" if r <= NEWEST else f"something that this version doesn't know (reason {r})"
        table.append(("Who changed the mode?", "The autopilot, too" if itself else "Reported by the autopilot", " ".join(f"{at(t)}: {title(w)} to {title(n)}, by {by(t, r)}." if r else f"{at(t)}: {title(w)} to {title(n)}, who asked isn't recorded." for t, w, n, r in turns[:8]) + (f" And {len(turns) - 8} more." if len(turns) > 8 else "")))
    odd = [x for x in turns if (x[3] in PILOT or x[3] == SWITCH and "radio" in flipped(x[0])) and any(abs(x[0] - t) < 500_000 for t in noise)]
    if odd:
        table.insert(0, ("Did the pilot ask for that mode?", "Doubtful", " ".join(f"{at(t)}: {title(n)}." for t, _, n, _ in odd[:4]) + " The log names the pilot's radio, but at least six radio channels jumped at that moment. A hand can't do that; interference or a lost link can."))
        sub += f" The change to {title(odd[0][2])} at {at(odd[0][0])} may not have come from the pilot: at least six radio channels jumped at once."
    if denied:
        table.append(("Did it refuse a mode?", f"Yes, {'once' if len(denied) == 1 else f'{len(denied)} times'}", " ".join(f"{at(t)}: {title(n)}." for t, n in denied[:6]) + " It does that when it can't fly the mode, for example without a good position."))
    if against:
        table.append(("Did the height follow the stick?", "No", " ".join(f"The stick said {'up' if up else 'down'} and the height went {'down' if up else 'up'} from {at(a)} to {at(b)}.{passed(a, b, up)}" for a, b, up in against[:4]) + " This shows that they disagree, not why. The height is the log's own estimate and can be wrong."))
    wrong = [(x["TimeUS"], ERRORS[x["Subsys"]]) for x in rows.get("ERR", []) if x.get("Subsys") in ERRORS and x.get("ECode") and flying(x["TimeUS"])]
    if wrong:
        table.append(("What did it report as failing?", f"{len(wrong)} report{'s' if len(wrong) > 1 else ''}", " ".join(f"{at(t)}: {w}." for t, w in wrong[:8]) + (f" And {len(wrong) - 8} more." if len(wrong) > 8 else "")))
    count = recounted(rows.get("DSF", []))
    if count:
        count["missed"] = missed(data, [x for x in rows["DSF"] if isinstance(x.get("Bytes"), int)], count["more"])
        count["more"] = [x for x in count["more"] if x not in count["missed"]]
    fits = lambda v, w: " ".join(f"Between {at(a)} and {at(b)}, {n:,} bytes {w}." for a, b, n in v[:4]) + (f" And in {len(v) - 4} more places." if len(v) > 4 else "")
    told = "About once a second the recorder notes how many bytes it wrote. "
    if not count:
        sealed = ("Can't tell", "ArduPilot logs aren't sealed, so this one could have been edited.")
    elif count["less"] or count["more"]:
        sealed = ("Yes, or parts were lost" if count["less"] else "Yes, something was added", told + " ".join(x for x in (fits(count["less"], "are missing") if count["less"] else "", fits(count["more"], "are too many") if count["more"] else "") if x) + (" A failing memory card can lose bytes too." if count["less"] else ""))
    else:
        bare, blind = count["bare"], count["missed"]
        said = f"All {count['notes']:,} notes fit the file to the byte, so nothing was cut out or put in between them with ordinary tools." if not bare and not blind else f"Of {count['notes']:,} notes none is short of bytes, so nothing was cut out with ordinary tools."
        if bare:
            said += f" In {len(bare)} place(s), first at {at(bare[0][0])}, the recorder left out a note, so something put in there would not show."
        if blind:
            low, most = min(n for *_, n in blind), max(n for *_, n in blind)
            said += f" In {len(blind)} place(s), first at {at(blind[0][0])}, a note counts {low if low == most else f'{low} to {most}'} bytes too few. That is just the size of the sensor readings right beside it, and this recorder can miss those when it writes both at the same moment. So readings of that size put in there would not show."
        if u["damaged"] > 100:
            said += f" {u['damaged']:,} bytes of the file can't be read, though."
        sealed = ("No bytes missing", told + said + " A number changed in place, or a cut by somebody who also corrected the notes, wouldn't show.")
    missing = [x for x in silent if _size(_cut([x], on)) > HOLE]  # a recorder may pause on the ground
    lost = max((x.get("Dp", 0) for x in rows.get("DSF", [])), default=0)
    table += [
        ("Was the log changed after recording?", "It contradicts itself" if (belied or sent or unlike) and sealed[0] in ("Can't tell", "No bytes missing") else sealed[0], sealed[1] + (" ".join([""] + [f"{title(n)} from {at(a)} to {at(b)} doesn't fit the height controller." for a, b, n, _ in belied[:4]]) if belied else "")
         + "".join(f" {title(n)} from {at(a)} to {at(b)} doesn't fit {k:,} orders from another computer (GUIP) in that time." for a, b, n, k in sent[:4]) + "".join(f" At {at(t)} the autopilot wrote \"{x}\", but the record of the mode {y}." for t, x, y in unlike[:4])),
        ("Is part of the flight missing?", f"Yes, {fmt_dur(_size(missing) * 1000)}" if missing else "Not while the motors were on" if silent and not (lost or u["damaged"] > 100) else "Small pieces" if lost or u["damaged"] > 100 else "No gap found",
         ((when(missing or silent) + (f" Nothing was recorded then, and the motors were off by the log's own reports before and after{', which is how ArduPilot is set to do it here' if param.get('LOG_DISARMED') == 0 else ''}. " if not missing else " Nothing was recorded then. " if len(silent) == len(quiet) else " Nothing was recorded then but a few stray messages. ") if silent else "") + (f"The recorder couldn't keep up and dropped {lost:,} messages. " if lost else "") + (f"{u['damaged']:,} bytes of the file can't be read." if u["damaged"] > 100 else "")).strip() or "There is no silence longer than two seconds."),
        ("Which modes was it in?", "Reported by the autopilot", ", ".join(f"{n} {fmt_dur(t * 1000)}" for n, t in sorted(time_in.items(), key=lambda x: -x[1])[:8]) + "." if time_in else "None with the motors on."),
        ("Did somebody move the stick while the autopilot flew?", "Found" if nudged else "None found" if heard else "Can't tell", " ".join(f"{at(a)} to {at(b)}, in {title(next((n for p, q, n in reversed(spans) if p <= a), None))}." for a, b in nudged[:6]) + (f" And {len(nudged) - 6} more." if len(nudged) > 6 else "") + (" This plane is set so that the stick steers along in these modes (STICK_MIXING)." if steers else " In these modes a stick can nudge the aircraft or take over, not steer" + (", unless the other computer reads it and flies by it." if _cut(nudged, outside) else ".")) if nudged else "" if heard else "For more than half of that time no good stick position is in this log." if any(sticks) else "No stick is in this log."),
    ]
    if shoved:
        table.insert(0, pushed_row(shoved, at, steers))
    if beside:
        table.insert(bool(shoved), held_row(beside, at, steers))
        sub = f"{sub} {held_note(beside)}"
    if linked:
        table.append(("Where did the stick's signal come from?", "A data link" if by_link else "A radio control and a data link", f"From {at(linked[0])} on, at least one channel of the radio was replaced over the data link (OMask). It can be a joystick or a touch screen, or a program that sends stick positions. The log can't tell which."))
    if noise:
        table.append(radio_row(noise, at))
    if belied:
        head, sub = "This log contradicts itself about who was in control", f"It says {title(belied[0][2])} from {at(belied[0][0])} to {at(belied[0][1])}, but the part of the autopilot that holds the height was {'at work then, and in that mode it never is' if belied[0][3] else 'silent then, and in that mode it never is'}. The record of the mode may have been edited; a damaged byte can do that too."
    elif sent:
        a, b, n, k = sent[0]
        head, sub = "This log contradicts itself about who was in control", f"It says {title(n)} from {at(a)} to {at(b)}, but in that time it also holds {k:,} orders where to go (GUIP), and the autopilot takes those only from another computer or its mission, never in that mode. The record of the mode may have been edited. A damaged or lost record can do that too."
    elif unlike:
        t, x, y = unlike[0]
        head, sub = "This log contradicts itself about who changed the mode", f"At {at(t)} the autopilot wrote \"{x}\", but the record of the mode {y}. One of the two may have been edited. A damaged or lost record can do that too, and so can a pilot who chose that mode in the same moment. {head}. {sub}"
    streams = from_ardupilot(read_bin(data, PHYSICS)["rows"])
    cuts, note = look(streams)
    if count and not cuts:
        note = "" if count["less"] else " The recorder's count of its bytes shows no piece cut out either."
    head, sub = answered(cuts, note, head, sub, table, lambda t: fmt_rel(t * 1000, base), lambda us: fmt_dur(us * 1000))
    if count and count["less"]:
        counted_out(table, sum(n for *_, n in count["less"]))
    if count and (count["less"] or count["more"]) and not cuts:
        first = min(count["less"] + count["more"])
        places = len(count["less"] + count["more"])
        head, sub = "This log was changed, or a part of it was lost" if count["less"] else "Something was added to this log", f"The recorder's own count of its bytes doesn't fit {'' if places == 1 else f'in {places} places, first '}between {at(first[0])} and {at(first[1])}. {head}. {sub}"
    motion = [r for r in rows.get("IMU", []) if not r.get("I")]
    inner = held_together(streams, True, [(r["TimeUS"], math.hypot(*a)) for r in motion if None not in (a := [r.get(k) for k in ("AccX", "AccY", "AccZ")])])
    head, sub = fits_inside(inner, table, at, head, sub)
    sensors = agree(_sensors(rows))
    agreed(sensors, table, at)
    copies = pasted([(r["TimeUS"], *(r.get(k) for k in ("GyrX", "GyrY", "GyrZ", "AccX", "AccY", "AccZ"))) for r in motion])
    head, sub = reported(copies, table, at, head, sub)
    head, sub = joined(more, out["size"], head, sub, table)
    simulated = any("SITL" in x.get("Message", "") for x in rows.get("MSG", [])) or any(k.startswith("SIM_") for k in param if k)
    if simulated:
        sub = f"This is a simulated flight. {sub}"
        table.insert(0, SIMULATED)
    clock = _utc(rows.get("GPS", []))
    ns = lambda cuts: [[a * 1000 + clock, b * 1000 + clock] for a, b in cuts]
    parts = [f"{w} {100 * n / flown:.0f}%" if n >= flown / 100 else f"{w} under 1%" for w, n in (("a person", P), ("the autopilot", A), ("another computer", O), ("unknown", U)) if n] if flown else []
    plain = {"split": f"Counted by time {on_words}: {', '.join(parts)}." if parts else "", "head": head, "sub": sub, "own": True, "total": max(1, end - start) * 1000, "start": base + clock, "person": ns(person), "unknown": ns(merged([*unknown, *outside])),
             "silent": ns(silent), "off": ns(without([[start, end]], on)), "hidden": [], "rows": table, "cant": CANT_SHOW, "sha": out["sha256"], "size": out["size"]}
    return {**out, "autopilot": version, "clock_ns": clock, "motors_on_ns": flown, "person_ns": P, "autopilot_ns": A, "other_computer_ns": O, "unknown_ns": U, "sensors_agree": sensors and {k: {**v, "places": [{**x, "from": x["from"] * 1000 + clock, "to": x["to"] * 1000 + clock} for x in v["places"]]} for k, v in sensors.items()}, "movement": inner and [{**x, "from": x["from"] * 1000 + clock, "to": x["to"] * 1000 + clock} for x in inner["places"]], "contradictions": 2 * (len(belied) + len(sent) + len(unlike) + max(len(cuts), len(count["less"] + count["more"]) if count else 0, len(copies))), "copied_over": [{k: x[k] if k in ("readings", "what") else x[k] * 1000 + clock for k in x} for x in copies], "recount": count and {"notes": count["notes"], **{k: [[a * 1000 + clock, b * 1000 + clock, n] for a, b, n in count[k]] for k in ("less", "more", "missed")}, "times": [t * 1000 + clock for t in count["times"]]}, "hidden_cuts": described(cuts, streams, clock),  # more than one counts, as in a PX4 log
            
            "mode_changes": [[t * 1000 + clock, title(w), title(n), r] for t, w, n, r in turns], "simulated": simulated, "pushed_in_vain": ns(shoved), "held_while_another_computer_flew": ns(beside), "radio_garbled": [t * 1000 + clock for t in noise], "changed_by_itself": len(itself), "stops_in_the_air": cut_off, "not_whole": [w for w, x in (("stops_in_the_air", cut_off), ("another_log_behind_it", more)) if x], "crash_reported": crash and crash * 1000 + clock, "in_control_then": names.get((held or spans[-1][1:])[1], ("unknown",))[0] if held or cut_off else None, "mode_refused": [[t * 1000 + clock, title(n)] for t, n in denied], "height_against_stick": ns([x[:2] for x in against]), "plain": plain}
