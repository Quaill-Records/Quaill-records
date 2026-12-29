"""Flight logs of the PX4 autopilot (.ulg), from drones and from rovers: who was in control, a person, the autopilot or another computer?

A PX4 log is not sealed, so this can't say whether it was edited. The autopilot writes its mode down in two places, though, and
an edit of only one of them shows. The reader is written from the published format: https://docs.px4.io/main/en/dev_log/ulog_file_format
"""
from __future__ import annotations

import bisect
import hashlib
import math
import re
import struct
from pathlib import Path

from .checks.closed import PX4, answered, counted_out, described, from_px4, look
from .checks.inner import held_together, reported as fits_inside
from .checks.pasted import pasted, reported
from .findings import NS, clean, fmt_dur, fmt_rel
from .plain import merged, without

ARDUPILOT = b"\xa3\x95\x80\x80\x59FMT"  # its first message describes the messages that describe messages (ardupilot.py)
MAGIC = b"ULog\x01\x12\x35"
CODES = {"int8_t": "b", "uint8_t": "B", "int16_t": "h", "uint16_t": "H", "int32_t": "i", "uint32_t": "I", "int64_t": "q", "uint64_t": "Q", "float": "f", "double": "d", "bool": "?", "char": "c"}
PERSON = {0: "Manual", 1: "Altitude", 2: "Position", 10: "Acro", 15: "Stabilized"}
AUTO = {3: "Mission", 4: "Hold", 5: "Return", 12: "Descend", 13: "Termination", 17: "Takeoff", 18: "Land", 19: "Follow", 20: "Precision land", 21: "Orbit", 22: "VTOL takeoff"}
OUTSIDE = {14: "Offboard", **{23 + i: f"External {i + 1}" for i in range(8)}}
LATER = {6: "Position slow", 7: "Guided course", 8: "Altitude cruise", 9: "Manual parking"}  # these numbers meant something else in older versions: the control flags decide
STICK = ("roll", "pitch", "yaw", "throttle", "y", "x", "r", "z", "data_source", "valid")  # x, y, z, r were the names before version 1.14
WANT = {
    "vehicle_status": ("nav_state", "arming_state", "failsafe", "nav_state_user_intention", "vehicle_type", "failure_detector_status"),
    "vehicle_control_mode": ("flag_control_manual_enabled", "flag_control_offboard_enabled", "flag_armed"),
    "manual_control_setpoint": STICK,
    "vehicle_land_detected": ("landed",),
    "vehicle_local_position": ("vz", "v_z_valid", "vx", "vy", "v_xy_valid"),
    "vehicle_local_position_setpoint": ("vz",),
    "vehicle_gps_position": ("time_utc_usec",),
    "sensor_gps": ("time_utc_usec",),
    "input_rc": ("values",),
    "logger_status": ("total_written_kb",),
    "action_request": ("action", "source", "mode"),
    "vehicle_command": ("command", "from_external"),
}
IN_MEMORY = 400_000  # bytes that the recorder may hold back before they reach the file
REACHED, STEP = 0.1, 0.02  # of the stick's half range: how far out it must be, and how far it must have moved since the last message
PAUSE = 500_000  # us: a stick that rests longer than this has stopped moving
HOLE = 2_000_000  # us without a word from the autopilot
ASKED = 0.5  # of the throttle stick's half range, away from the middle: a clear order to climb or to sink
CLIMB = 0.5  # m/s the wrong way
WRONG = 2_000_000  # us of it before it is said
MOMENT = 300_000  # us: a mode asked for and not yet switched to is no refusal
PUSHED = 500_000  # us: a shorter push may be a bump
MOST_CHANGES = 5000  # of the mode, in one log; the most in a real one so far is far below a hundred
AT_ONCE = 300  # records of the mode around one moment that are looked at; a real log has a few a second
NEAR = 500_000  # us: how long the two records of the mode may differ around a change
BY_LINK = " The stick's positions came over a data link, though: from a person's joystick or screen, or from a program. The log can't tell which."
SIMULATED = ("Was it a real flight?", "No, simulated", "The log says that it was recorded in a simulator.")
CORRECTS = 6.0  # degrees; the most that an honest PX4 flight was seen to correct its attitude by, without counting it, was 4.8
CANT_SHOW = [
    "Who the person was, and how well they or the software flew.",
    "What happened while the log was off. It usually starts when the motors do.",
    "Whether the file was edited by somebody who knows the format. PX4 logs aren't sealed.",
]


class NotReadable(ValueError):
    pass


def too_restless(n: int) -> str:
    return f"its mode changes {n:,} times, as in no real flight, so the log is damaged or was made up"


def is_flight_log(path) -> bool:
    try:
        with open(path, "rb") as f:
            head = f.read(8000)
            size = f.seek(0, 2)
    except OSError:
        return False
    if head[:7] == MAGIC or head[:8] == ARDUPILOT:
        return True
    from .dji import ends_early, is_dji_log

    return str(path).lower().endswith(".txt") and (is_dji_log(head[:12], size) or ends_early(head, size))


def _layout(name: str, formats: dict, depth: int = 0):
    """[(field, struct code, length if it is an array, offset)] and the size in bytes"""
    if depth > 8 or name not in formats:
        raise NotReadable(f"the log doesn't describe its messages of type {name}")
    out, at = [], 0
    for f in formats[name]:
        m = re.fullmatch(r"([\w/-]+)(?:\[(\d+)\])?\s+(\w+)", f)
        if not m:
            raise NotReadable(f"the log describes a field as {f[:60]!r}")
        kind, n, was = m[1], int(m[2] or 1), at
        if kind in CODES:
            out.append((m[3], CODES[kind], n if m[2] else 0, at))
            at += struct.calcsize("<" + CODES[kind]) * n
        else:
            at += _layout(kind, formats, depth + 1)[1] * n
        if not was < at <= 65_535:  # no message is longer; types nested in each other, with nothing in them, could go on for ever
            raise NotReadable(f"the log describes its messages of type {name} as longer than a message can be, or as empty")
    return out, at


def one_log(data: bytes, begins: bytes) -> tuple[bytes, int]:
    """the first log in the file, and the bytes behind it that begin like another one. Joined logs would be read as one flight."""
    at = data.find(begins, len(begins))
    return (data, 0) if at < 0 else (data[:at], len(data) - at)


def joined(more: int, size: int, head: str, sub: str, rows: list) -> tuple[str, str]:
    """the report on a file with another log behind the first; rows are changed in place"""
    if not more:
        return head, sub
    rows.insert(0, ("Is it one log?", "No", f"Another one begins {size - more:,} bytes into the file, and nothing from there on was read. An autopilot begins a new file for each log, so somebody joined them, or a program that copied them did."))
    return "This file holds more than one log, and only the first is read here", f"{head}. {sub}"


def read_ulog(data: bytes, want: dict) -> dict:
    """rows: {topic: [(time in us, value, ...)]} of the first sensor of each kind, in the order of want; a field that this version lacks is None"""
    if data[:7] != MAGIC or len(data) < 16:
        raise NotReadable("this is not a PX4 flight log")
    begin, end = struct.unpack_from("<Q", data, 8)[0], len(data)
    formats: dict = {}
    subs: dict = {}
    rows: dict = {}
    info: dict = {}
    laid: dict = {}  # a topic can be announced any number of times
    drops, p, now, cut, lost = [], 16, begin, False, 0
    places: list[tuple[int, int, float]] = []
    counting = None
    try:
        while p < end:
            if p + 3 > end:
                cut = True
                break
            size, kind = struct.unpack_from("<Hc", data, p)
            q = p + 3
            p = q + size
            if p > end:
                cut = True
                break
            if kind == b"D":
                got = subs.get(struct.unpack_from("<H", data, q)[0])
                if got and size >= 10:
                    t = struct.unpack_from("<Q", data, q + 2)[0]
                    now = max(now, t)
                    fields, into = got
                    into.append((t, *(None if s is None or q + 2 + o + s.size > p else s.unpack_from(data, q + 2 + o) if many else s.unpack_from(data, q + 2 + o)[0] for s, o, many in fields)))
                    if into is counting and into[-1][1] is not None:
                        places.append((t, q - 3, into[-1][1] * 1024))
            elif kind == b"A":
                name = data[q + 3 : p].decode("utf-8", "replace")
                if name in want and data[q] == 0:
                    have = {a: (struct.Struct("<" + c * (many or 1)), o, many) for a, c, many, o in laid.get(name) or laid.setdefault(name, _layout(name, formats)[0])}
                    subs[struct.unpack_from("<H", data, q + 1)[0]] = ([have.get(f, (None, 0, 0)) for f in want[name]], rows.setdefault(name, []))
                    if name == "logger_status":
                        counting = rows[name]
            elif kind == b"F":
                name, _, fields = data[q:p].decode("ascii", "replace").partition(":")
                formats.setdefault(name, [x.strip() for x in fields.split(";") if x.strip()])
            elif kind == b"I":
                key, value = data[q + 1 : q + 1 + data[q]].decode("ascii", "replace"), data[q + 1 + data[q] : p]
                if key.startswith("char"):
                    info[key.partition(" ")[2]] = value.decode("utf-8", "replace")
            elif kind == b"O":
                drops.append((now, struct.unpack_from("<H", data, q)[0]))
            elif kind == b"B":
                if any(data[q + 9 : q + 16]) or data[q + 8] & ~1:
                    raise NotReadable("this log was written by a newer version, in a way that this reader doesn't know")
            elif not 32 < kind[0] < 127:
                lost = end - q + 3  # lost its place in a damaged file
                break
    except (struct.error, IndexError) as e:
        raise NotReadable(f"the log is damaged: {e}") from None
    for r in rows.values():
        r.sort(key=lambda x: x[0])
    return {"rows": rows, "info": info, "dropouts": drops, "begin": begin, "cut": cut, "lost": lost, "places": places}


def short_of(places) -> tuple[int, int, int, int] | None:
    """The recorder notes about once a second how much it has written so far. Later on, does a note stand nearer to the start of the file than
    that? (last time it fit, first time it didn't, bytes missing at least, how many notes), or None. A cut smaller than what the recorder held
    in memory at that moment, up to about 90,000 bytes, isn't found."""
    if not places or not 0 <= places[0][1] - places[0][2] <= IN_MEMORY or not all(math.isfinite(w) for _, _, w in places):
        return None  # these counts are about another file
    before = places[0][0]
    for t, at, written in places:
        if at < written - 1024:
            return before, t, int(max(w - a for _, a, w in places)), len(places)
        before = t
    return None


def garbled(radio) -> list[int]:
    """when at least six channels of the radio jumped at once. A hand on two sticks and a switch moves five at most (seen: 79 real flights);
    interference, a lost link, or a transmitter switched on or off moves them all. radio: [(us, [channels in us])]"""
    return [b[0] for a, b in zip(radio, radio[1:]) if b[0] - a[0] < 700_000 and sum(abs((y or 0) - (x or 0)) > 100 for x, y in zip(a[1], b[1])) >= 6]


def drift_row(cuts, at) -> tuple:
    """cuts: [(from, to, mode, fastest)]. Real untouched flights do this in the wind, so it accuses nobody."""
    return ("Did it travel while nobody touched the sticks?", f"Yes, for {fmt_dur(_size([x[:2] for x in cuts]) * 1000)}", " ".join(f"{at(a)} to {at(b)}, in {n}, at up to {fast:.0f} m/s." for a, b, n, fast in cuts[:5]) + (f" And {len(cuts) - 5} more." if len(cuts) > 5 else "")
            + " In that mode it should stop and hold its place. Strong wind, a wrong position or a fault can do this, and so can a changed record of the mode.")


def drift_head(cuts, at) -> tuple[str, str]:
    a, b, n, fast = max(cuts, key=lambda x: x[1] - x[0])
    return (f"It travelled on for {fmt_dur((b - a) * 1000)} while nobody touched the sticks", f"From {at(a)} to {at(b)}, at up to {fast:.0f} m/s, in {n}, a mode in which it should hold its place. The wind, a wrong position or a fault can do that.")


def whose(kind) -> str:
    return {"person": "a person was in control", "auto": "the autopilot was in control", "outside": "another computer was in control"}.get(kind, "who was in control is unknown")


def tipped(status) -> int | None:
    """when a multicopter first reported, with the motors on, that it had rolled or pitched too far"""
    return next((x[0] for x in status if x[2] == 2 and x[5] in (None, 1) and x[6] and int(x[6]) & 3), None)


def aloft(status, landed, moves, end) -> float | None:
    """m/s at the last moment of a recording that stops with the motors on, off the ground and moving; else None"""
    if not status or status[-1][2] != 2 or not landed or landed[-1][1] or not moves or end - moves[-1][0] > 2_000_000:
        return None
    v = [x for x in (moves[-1][1], moves[-1][3], moves[-1][4]) if x is not None]
    speed = math.hypot(*v)
    return speed if len(v) == 3 and moves[-1][5] is not False and speed > 3 else None


def _coasted(status, sticks, moves) -> list[list]:
    """[from, to, fastest]: Position mode, where a multicopter stops when the sticks are let go, and it travelled on with the sticks at rest.
    Wind, a wrong position, or a changed record of the mode."""
    out, i, j, rest, run, now = [], 0, 0, None, None, None
    for t, _, _, vx, vy, ok in moves:
        while i < len(status) and status[i][0] <= t:
            now = status[i]
            i += 1
        while j < len(sticks) and sticks[j][0] <= t:
            x = sticks[j]
            v = [a if a is not None else b for a, b in ((x[1], x[5]), (x[2], x[6]), (x[3], x[7]))]
            still = x[10] is not False and all(a is not None and abs(a) < 0.05 for a in v)
            rest = (x[0] if rest is None else rest) if still else None
            j += 1
        if now and now[1] == 2 and now[2] == 2 and now[5] in (None, 1) and rest is not None and t - rest > 4_000_000 and ok is not False and vx is not None and vy is not None and math.hypot(vx, vy) > 3:
            run = [t, t, math.hypot(vx, vy)] if run is None else [run[0], t, max(run[2], math.hypot(vx, vy))]
            continue
        if run and run[1] - run[0] >= 3_000_000:
            out.append(run)
        run = None
    return out + ([run] if run and run[1] - run[0] >= 3_000_000 else [])


def listened(times, inside) -> bool:
    """was the stick recorded for at least half of that time? One that nobody recorded can't be said to have rested. times: us of each good record"""
    if not inside:
        return bool(times)
    return 2 * _size(_both(merged([t, t + 1_000_000] for t in times), inside)) >= _size(inside)


def pushed(axes, auto, noise) -> list[list[int]]:
    """[from, to]: a stick went from its middle to more than half its way and stayed there, and the autopilot kept flying: somebody may have
    tried to take over. A stick that rests off its middle all flight long isn't that. axes: roll, pitch, yaw, each [(us, -1 to 1)]"""
    out = []
    for axis in axes:
        rest = since = last = None
        for t, v in [*axis, (float("inf"), 0.0)]:
            if abs(v) > 0.5 and t != float("inf"):
                if since is None and rest is not None and t - rest < 1_000_000:
                    since = t
                last = t
                continue
            if since is not None:
                out += [c for c in _both([[since, last]], auto) if c[1] - c[0] >= PUSHED]
                since = None
            if abs(v) < 0.2:
                rest = t
    return without(merged(out), near_noise(noise))


def pushed_row(cuts, at, steers=False) -> tuple:
    if steers:
        return ("Did somebody steer along with the autopilot?", "Found", " ".join(f"{at(a)} to {at(b)}." for a, b in cuts[:6]) + (f" And {len(cuts) - 6} more." if len(cuts) > 6 else "")
                + " A stick was held more than halfway out while the autopilot flew. This plane is set so that the stick then steers along (STICK_MIXING), so what it did there wasn't the autopilot's doing alone.")
    return ("Did somebody try to take over?", "Maybe", " ".join(f"{at(a)} to {at(b)}." for a, b in cuts[:6]) + (f" And {len(cuts) - 6} more." if len(cuts) > 6 else "")
            + " A stick was held more than halfway out while the autopilot kept flying. In these modes that nudges it at most. To take over, the mode has to change.")


def pushed_head(cuts, at, person, steers=False) -> tuple[str, str]:
    if steers:
        return (f"Somebody steered along while the autopilot flew, for {fmt_dur(_size(cuts) * 1000)}{'' if len(cuts) == 1 else ' in all'}",
                f"{'At' if len(cuts) == 1 else 'First at'} {at(cuts[0][0])} a stick was held far out, and this plane is set so that the stick then steers along with the autopilot.")
    got = next((a for a, _ in person if cuts[0][0] < a < cuts[-1][1] + 5_000_000), None)
    return (f"Somebody pushed the stick and the autopilot kept flying, for {fmt_dur(_size(cuts) * 1000)}{'' if len(cuts) == 1 else ' in all'}",
            f"{'At' if len(cuts) == 1 else 'First at'} {at(cuts[0][0])}. " + (f"A mode that a person flies in began {fmt_dur((got - cuts[0][0]) * 1000)} after the first push." if got is not None else "They may have thought that they had taken over."))


def held_row(cuts, at, steers=False) -> tuple:
    return ("Was a stick held far out while another computer flew?", "Yes", " ".join(f"{at(a)} to {at(b)}." for a, b in cuts[:6]) + (f" And {len(cuts) - 6} more." if len(cuts) > 6 else "")
            + (" This plane is set so that the stick then steers along (STICK_MIXING)." if steers else " The program on that computer may read the stick and fly by it, so this can be ordinary flying. It can also be somebody who tried to take over; for that, the mode has to change."))


def held_note(cuts) -> str:
    """not a headline: with another computer flying, a stick held far out is often how that computer is steered"""
    return f"A stick was held far out for {fmt_dur(_size(cuts) * 1000)} while another computer flew; that computer may have flown by it."


def radio_row(times, at) -> tuple:
    return ("Did the radio work cleanly?", f"No, garbled {'once' if len(times) == 1 else f'{len(times)} times'}", " ".join(f"{at(t)}." for t in times[:6]) + (f" And {len(times) - 6} more." if len(times) > 6 else "")
            + " At least six radio channels jumped at once. A hand can't do that; interference, a lost link, or switching the transmitter on or off can. What the sticks and switches say at that moment may not be what the pilot did.")


def near_noise(times) -> list[list[int]]:
    return [[t - 1_000_000, t + 1_000_000] for t in times]


def _kind(mode, manual, offboard) -> str:
    if mode in PERSON:
        return "person"
    if mode in AUTO:
        return "auto"
    if mode == 14 or mode in OUTSIDE and not manual:  # an external mode in which the stick counts: either may have flown
        return "outside"
    if mode in OUTSIDE:
        return "unknown"
    return "unknown" if manual is None else "outside" if offboard else "person" if manual else "auto"


def _hands(sticks) -> list[list[int]]:
    """when the stick was being moved. The throttle is left out: people rest it anywhere, also while the autopilot flies."""
    out: list[list[int]] = []
    last = None
    for t, *v in sticks:
        if v[9] is False:
            last = None
            continue
        now = [0.0 if x is None or x != x else x for x in (v[0:3] if v[0] is not None else v[4:7])]
        if last is not None and any(abs(a - b) > STEP for a, b in zip(now, last)) and max(map(abs, now)) > REACHED:
            if out and t - out[-1][1] <= PAUSE:
                out[-1][1] = t
            else:
                out.append([t, t])
        last = now
    return out


def _refused(status, end) -> list[list]:
    """[from, to, mode asked for, mode flown]: the autopilot flew another mode than the one that was chosen. Logged since version 1.14."""
    out: list[list] = []
    for i, (t, mode, armed, _, asked, *_) in enumerate(status):
        to = status[i + 1][0] if i + 1 < len(status) else end
        if armed != 2 or asked is None or asked == mode or not to > t:
            continue
        if out and out[-1][1] == t and out[-1][2:] == [asked, mode]:
            out[-1][1] = to
        else:
            out.append([t, to, asked, mode])
    return [x for x in out if x[1] - x[0] >= MOMENT]


def _against(sticks, heights, status, end) -> list[list]:
    """[from, to, was it told to climb]: in the modes where the throttle stick asks for a climb speed, the height went the other way.
    The height is the log's own estimate. Multicopters only: in a plane another stick asks for it."""
    inside = [[t, status[i + 1][0] if i + 1 < len(status) else end] for i, (t, mode, armed, _, _, kind, *_) in enumerate(status) if armed == 2 and mode in (1, 2) and kind == 1]
    ht = [x[0] for x in heights]
    old = all(x[4] is None for x in sticks)  # since 1.14 the throttle runs from -1 to 1; before, z ran from 0 to 1
    out: list[list] = []
    k = 0
    for t, *v in sticks:
        while k < len(inside) and inside[k][1] < t:
            k += 1
        x = v[3] if not old else None if v[7] is None else 2 * v[7] - 1
        i = bisect.bisect_right(ht, t) - 1
        if k == len(inside) or t < inside[k][0] or x is None or v[9] is False or i < 0 or t - ht[i] > PAUSE:
            continue
        vz = heights[i][1]
        if vz is None or vz != vz or heights[i][2] is False or abs(x) < ASKED or vz * x < CLIMB * abs(x):  # vz counts downwards
            continue
        if out and t - out[-1][1] <= PAUSE and out[-1][2] == (x > 0):
            out[-1][1] = t
        else:
            out.append([t, t, x > 0])
    return [x for x in out if x[1] - x[0] >= WRONG]


def _passed_on(asked, a: int, b: int, up: bool) -> str:
    """what the autopilot itself asked of the aircraft in that time"""
    v = [x[1] for x in asked if a <= x[0] <= b and x[1] is not None and x[1] == x[1]]
    same = sum((x < 0) == up and abs(x) > 0.1 for x in v)  # counted downwards
    if len(v) < 5:
        return ""
    if same > 0.8 * len(v):
        return " The autopilot passed the order on, and the aircraft didn't follow: the motors, the battery, the wind, or the height estimate itself could be why."
    return " The autopilot itself asked for something else than the stick." if same < 0.2 * len(v) else ""


def _both(a, b) -> list[list[int]]:
    if len(a) * len(b) < 10_000 or any(x[1] > y[0] for x, y in zip(b, b[1:])):
        return [[max(p, u), min(q, v)] for p, q in a for u, v in b if max(p, u) < min(q, v)]
    ends = [v for _, v in b]
    out = []
    for p, q in a:
        for k in range(bisect.bisect_right(ends, p), len(b)):
            u, v = b[k]
            if u >= q:
                break
            if max(p, u) < min(q, v):
                out.append([max(p, u), min(q, v)])
    return out


def _size(cuts) -> int:
    return sum(b - a for a, b in cuts)


SWITCH_MODE, SET_MODE = 5, {176, 100_000, 100_001}  # action_request.action, vehicle_command.command
RADIO = {0: "the pilot's sticks, held in a certain position", 1: "a switch on the pilot's radio", 2: "a button on the pilot's radio", 3: "the mode switch on the pilot's radio"}


def chosen_by(status: list, asked: list, told: list) -> list[tuple]:
    """[(time, mode before, mode after, who)] for each time another mode was chosen. A radio's request counts only if it asked for just that mode"""
    out = []
    clocks = {id(x): [r[0] for r in x] for x in (asked, told)}
    for p, q in zip(status, status[1:]):
        if p[4] is None or q[4] is None or p[4] == q[4]:
            continue
        near = lambda rows: rows[bisect.bisect_right(clocks[id(rows)], q[0] - 1_200_000) : bisect.bisect_left(clocks[id(rows)], q[0] + 300_000)][-AT_ONCE:]  # noqa: E731, B023
        radio = [x for x in near(asked) if x[1] == SWITCH_MODE and x[3] == q[4]]
        sent = [x for x in near(told) if x[1] in SET_MODE]
        who = RADIO.get(radio[-1][2]) if radio else ("a message from outside, such as a ground station, an app or another computer" if sent[-1][2] else "the autopilot's own programs") if sent else None
        out.append((q[0], p[4], q[4], who))
    return out


def check_flight(path: str) -> dict:
    """{"log", "error"} or the answer: the same sentences as quaill/plain.py gives for a robot log, and the numbers behind them. Times are in ns."""
    data = Path(path).read_bytes()
    if data[:8] == ARDUPILOT:
        from .ardupilot import check_ardupilot

        return check_ardupilot(path, data)
    if data[:7] != MAGIC:
        from .dji import check_dji, ends_early, is_dji_log

        if is_dji_log(data[:12], len(data)) or ends_early(data[:8000], len(data)):
            return check_dji(path, data)
    out = {"log": path, "sha256": hashlib.sha256(data).hexdigest(), "size": len(data)}
    data, more = one_log(data, MAGIC)
    try:
        u = read_ulog(data, WANT)
    except NotReadable as e:
        return {**out, "error": str(e)}
    get = lambda name: u["rows"].get(name, [])
    status, flags = [x for x in get("vehicle_status") if x[1] is not None], [x for x in get("vehicle_control_mode") if x[1] is not None]
    if not status:
        return {**out, "error": "the autopilot's mode is not in this log, so it can't show who was in control"}
    if (n := sum(p[1:3] != q[1:3] or p[4] != q[4] for p, q in zip(status, status[1:]))) > MOST_CHANGES:
        return {**out, "error": too_restless(n)}
    seen = sorted({x[0] for name in WANT if name not in ("input_rc", "logger_status", "action_request", "vehicle_command") for x in get(name)})
    start, end = min(u["begin"], status[0][0]), seen[-1]
    seen = [start, *(t for t in seen if t > start)]
    ft = [x[0] for x in flags]
    who: dict[str, list] = {"person": [], "auto": [], "outside": [], "unknown": []}
    names: dict[str, int] = {}
    open_stick: list[tuple] = []
    for i, (t, mode, armed, *_) in enumerate(status):
        to = status[i + 1][0] if i + 1 < len(status) else end
        if armed == 2 and to > t:
            f = flags[max(0, bisect.bisect_right(ft, t + NEAR) - 1)] if flags else (0, None, None)
            both = f[1] and not (mode in OUTSIDE and any(not x[1] for x in flags[bisect.bisect_left(ft, t - NEAR) : bisect.bisect_right(ft, to + NEAR)]))  # around a change the two may differ
            who[_kind(mode, both, f[2])].append([t, to])
            if mode in OUTSIDE and mode != 14 and both:
                open_stick.append((t, mode))
            name = {**PERSON, **AUTO, **OUTSIDE, **LATER}.get(mode, f"mode {mode}")
            names[name] = names.get(name, 0) + to - t
    silent = [[a, b] for a, b in zip(seen, seen[1:]) if b - a > HOLE]
    motion = read_ulog(data, {"sensor_combined": ("gyro_rad", "accelerometer_m_s2")})["rows"].get("sensor_combined", [])
    felt = sorted({*seen, *(r[0] for r in motion)})
    nothing = [[a, b] for a, b in zip(felt, felt[1:]) if b - a > HOLE]  # the sensors were silent too
    mute = [x for x in silent if not _both([x], nothing)]  # they weren't: only the word on who was in control is missing
    on = merged(x for v in who.values() for x in v)
    person, auto, outside, unknown = (without(who[k], silent) for k in ("person", "auto", "outside", "unknown"))
    unknown = merged([*unknown, *_both(on, silent)])
    # the two records of the mode
    st = [x[0] for x in status]
    def around(t):
        i = max(0, bisect.bisect_left(st, t - NEAR) - 1)
        return status[i : min(i + AT_ONCE, bisect.bisect_right(st, t + NEAR))]

    differ = []
    for t, manual, offboard, _ in flags:
        near = around(t)
        if near and not any(x[1] not in PERSON and x[1] not in AUTO and x[1] != 14 or ((x[1] in PERSON) == bool(manual) and (x[1] == 14) == bool(offboard)) for x in near):
            differ.append(t)
    # and the two records of whether the motors were on
    switched = [t for t, _, _, armed in flags if armed is not None and (near := around(t)) and not any((x[2] == 2) == armed for x in near)]
    agrees = len(differ) < 2 and len(switched) < 2
    noise = [t for t in garbled([x for x in get("input_rc") if x[1]]) if any(a <= t <= b for a, b in on)]
    hands = without(_hands(get("manual_control_setpoint")), near_noise(noise))
    axis = lambda new, old: [(x[0], x[new] if x[new] is not None else x[old]) for x in get("manual_control_setpoint") if x[10] is not False and (x[new] if x[new] is not None else x[old]) is not None]
    itself = merged([*auto, *outside])  # no hand is needed then, whichever computer flies
    axes = [axis(1, 5), axis(2, 6), axis(3, 7)]
    shoved, beside = pushed(axes, auto, noise), pushed(axes, outside, noise)
    drifted = _coasted(status, get("manual_control_setpoint"), get("vehicle_local_position"))
    lost = sum(ms for _, ms in u["dropouts"])
    kind = u["info"].get("sys_name", "")
    refused = _refused(status, end)
    against = _against(get("manual_control_setpoint"), get("vehicle_local_position"), status, end)
    clock = next((x[1] * 1000 - x[0] * 1000 for name in ("vehicle_gps_position", "sensor_gps") for x in get(name) if x[1] and x[1] > 1_400_000_000_000_000), 0)
    ns = lambda cuts: [[a * 1000 + clock, b * 1000 + clock] for a, b in cuts]
    total, flown, base = max(1, end - start) * 1000, _size(on) * 1000, start * 1000
    P, A, O, U = (_size(x) * 1000 for x in (person, auto, outside, unknown))
    nudged = [x for x in _both(hands, itself) if x[1] - x[0] > 200_000] or merged([*shoved, *beside])
    heard = listened([x[0] for x in get("manual_control_setpoint") if x[10] is not False], itself)
    source = {x[9] for x in get("manual_control_setpoint") if x[9]}
    by_link = bool(source) and all(s > 1 for s in source)
    of = f"of the {fmt_dur(flown)} with the motors on"
    if len(differ) > 1:
        head, sub = "This log contradicts itself about who was in control", f"The autopilot writes its mode down in two places, and they disagree {len(differ)} times, first at {fmt_rel(differ[0] * 1000, base)}. In an untouched file they agree. An edit does this, and damaged bytes can too."
    elif len(switched) > 1:
        head, sub = "This log contradicts itself about whether the motors were on", f"The autopilot writes that down in two places, and they disagree {len(switched)} times, first at {fmt_rel(switched[0] * 1000, base)}. In an untouched file they agree. An edit does this, and damaged bytes can too."
    elif not flown:
        head, sub = "The motors were never switched on in this log", "So nobody was in control of anything."
    elif U >= max(P, A, O):
        head, sub = f"Who was in control is unknown for {fmt_dur(U)} {of}", "The reasons are below."
    elif O >= max(P, A):
        head, sub = f"Another computer was in control for {fmt_dur(O)} {of}", "The autopilot took its commands from outside. This log can't say whether a person was behind that computer."
    elif P >= A:
        head, sub = f"A person was in control for {fmt_dur(P)} {of}", "That is the time in modes that a person flies or drives in, hands on the stick or not." + (BY_LINK if by_link else "")
    else:
        head, sub = f"The autopilot was in control for {fmt_dur(A)} {of}", f"A person was for {fmt_dur(P)}." if P else "No person took over."
    before = f"{head}. {sub}"
    title = lambda n: {**PERSON, **AUTO, **OUTSIDE, **LATER}.get(n, f"mode {n}")
    if flown and agrees and (refused or shoved or against):  # what somebody opens the log for: it didn't do what it was told
        sub = f"{head}. {sub}"
        if refused:
            a, b, asked, got = refused[0]
            head = f"The autopilot didn't fly the chosen mode {'once' if len(refused) == 1 else f'{len(refused)} times'}, for {fmt_dur(_size([x[:2] for x in refused]) * 1000)}"
            sub = f"First at {fmt_rel(a * 1000, base)}: {title(asked)} was chosen, {title(got)} was flown. {sub}"
        elif shoved:
            head, first = pushed_head(shoved, lambda t: fmt_rel(t * 1000, base), person)
            sub = f"{first} {sub}"
        else:
            a, b, up = max(against, key=lambda x: x[1] - x[0])
            same = [x[:2] for x in against if x[2] == up]
            head = f"The height went {'down' if up else 'up'} while the stick said {'up' if up else 'down'}, for {fmt_dur(_size(same) * 1000)}{'' if len(same) == 1 else ' in all'}"
            sub = f"{'From' if len(same) == 1 else 'The longest time from'} {fmt_rel(a * 1000, base)} to {fmt_rel(b * 1000, base)}, by the log's own estimate of the height.{_passed_on(get('vehicle_local_position_setpoint'), a, b, up)} {sub}"
    if drifted:
        rows_drift = [(a, b, "Position", fast) for a, b, fast in drifted]
    if drifted and flown and agrees and not refused:
        head, first = drift_head(rows_drift, lambda t: fmt_rel(t * 1000, base))
        sub = f"{first} {before}"
    fell, fast = tipped(status), aloft(status, [x for x in get("vehicle_land_detected") if x[1] is not None], get("vehicle_local_position"), end)
    then = None
    if flown and agrees and (fell is not None or fast):  # who was in control when it happened?
        t = fell if fell is not None else end
        x = [y for y in status if y[0] < t][-1:] or status[:1]
        f = flags[max(0, bisect.bisect_left(ft, t) - 1)] if flags else (0, None, None)
        then = _kind(x[0][1], f[1], f[2])
        moved = "" if not get("manual_control_setpoint") else " The sticks moved in the 10 seconds before." if _both(hands, [[t - 10_000_000, t]]) else " The sticks didn't move in the 10 seconds before."
        what = "The autopilot reported that it had tipped too far" if fell is not None else f"The recording stops while it was still flying, at {fast:.0f} m/s"
        head = f"{'The autopilot reported that it tipped too far' if fell is not None else 'The recording stops in the air'}, and {whose(then)}"
        sub = f"{what}, at {fmt_rel(t * 1000, base)}, in {title(x[0][1])}.{moved} That doesn't show the cause. {before}"
    parts = [f"{w} {100 * n / flown:.0f}%" if n >= flown / 100 else f"{w} under 1%" for w, n in (("a person", P), ("the autopilot", A), ("another computer", O), ("unknown", U)) if n] if flown else []
    listed = ", ".join(f"{n} {fmt_dur(t * 1000)}" for n, t in sorted(names.items(), key=lambda x: -x[1])[:8])
    when = lambda cuts: " ".join(f"{fmt_rel(a * 1000, base)} to {fmt_rel(b * 1000, base)}." for a, b in cuts[:6]) + (f" And {len(cuts) - 6} more." if len(cuts) > 6 else "")
    mode_at = lambda t: title(status[max(0, bisect.bisect_right(st, t) - 1)][1])
    within = lambda cuts: " ".join(f"{fmt_rel(a * 1000, base)} to {fmt_rel(b * 1000, base)}, in {mode_at(a)}." for a, b in cuts[:6]) + (f" And {len(cuts) - 6} more." if len(cuts) > 6 else "")
    breaks = "The file ends in the middle of a message, so whatever came after that isn't in it. A battery that is pulled out can do that, and so can a copy that stopped early or a cut." if u["cut"] else f"The last {u['lost']:,} bytes of the file can't be read." if u["lost"] else ""
    fail = merged([t, status[i + 1][0] if i + 1 < len(status) else end] for i, (t, _, armed, bad, *_) in enumerate(status) if bad and armed == 2)
    less = short_of(u["places"])
    lacks = f"About once a second the recorder notes how much it has written. Up to {fmt_rel(less[0] * 1000, base)} that fits the file. From {fmt_rel(less[1] * 1000, base)} on at least {less[2]:,} bytes are missing. A failing memory card can lose bytes too." if less else ""
    rows = [
        ("Was the log changed after recording?", "Yes, or parts were lost" if less else "It contradicts itself" if not agrees else "Can't tell", lacks or "PX4 logs aren't sealed, so this one could have been edited." + (" This log lacks the second place where the autopilot writes its mode, so there is nothing to hold the first against." if not flags else "" if differ or open_stick else " The two places where the autopilot writes its mode agree.")),
        ("Is part of the flight missing?", f"Yes, {fmt_dur(_size(nothing) * 1000)}" if nothing else f"Yes, the record of who was in control, {fmt_dur(_size(mute) * 1000)}" if mute else f"Small pieces, {fmt_dur(lost * 10**6)} in all" if lost else "The end may be" if breaks else "No gap found",
         ((when(nothing) + " Nothing was recorded then. " if nothing else "") + (when(mute) + " The sensors were recorded then, but not who was in control. " if mute else "") + (f"The recorder couldn't keep up {len(u['dropouts'])} times. " if u["dropouts"] else "") + breaks).strip() or "There is no silence longer than two seconds."),
        ("Which modes was it in?", "Reported by the autopilot", (listed + "." if listed else "None with the motors on.")),
        ("Did somebody move the stick while the autopilot flew?", "Found" if nudged else "None found" if heard else "Can't tell",
         within(nudged) + " In these modes a stick can nudge the aircraft or take over, not steer" + (", unless the other computer reads it and flies by it." if _both(nudged, outside) else ".") if nudged else "" if heard else "For more than half of that time the log holds no stick position that the autopilot took as valid." if get("manual_control_setpoint") else "No stick is in this log."),
    ]
    if chosen := chosen_by(status, get("action_request"), get("vehicle_command")):
        name = lambda n: {**PERSON, **AUTO, **OUTSIDE, **LATER}.get(n, f"mode {n}")  # noqa: E731
        each = " ".join(f"{fmt_rel(t * 1000, base)}: {name(a)} to {name(b)}, " + (f"by {who}." if who else "who asked isn't recorded.") for t, a, b, who in chosen[:8])
        rows.append(("Who chose another mode?", "Reported by the autopilot" if any(x[3] for x in chosen) else "Can't tell", each + (f" And {len(chosen) - 8} more." if len(chosen) > 8 else "")))
    if open_stick:
        rows.insert(0, ("Did another computer fly it?", "Can't tell", f"From {fmt_rel(open_stick[0][0] * 1000, base)} on the log says {title(open_stick[0][1])}, a mode that another computer flies. But the second place where the autopilot writes its mode says that the stick counted then. A program that passes the stick on looks like that, and so does a changed record of the mode."))
    if source:
        far = any(s > 1 for s in source)
        rows.append(("Where did the stick's signal come from?", "A data link" if source == {x for x in source if x > 1} else "A radio control and a data link" if far else "A radio control", "Over a data link it can be a joystick or a touch screen, or a program that sends stick positions. The log can't tell which." if far else ""))
    if refused:
        pairs = {}
        for a, b, asked, got in refused:
            pairs.setdefault((asked, got), []).append([a, b])
        rows.insert(0, ("Did it fly the mode that was chosen?", f"No, {'once' if len(refused) == 1 else f'{len(refused)} times'} it didn't", " ".join(f"{title(q)} was chosen and {title(g)} flown {'once' if len(c) == 1 else f'{len(c)} times'}: {when(c)}" for (q, g), c in sorted(pairs.items(), key=lambda x: -_size(x[1]))[:4]) + " It does that when something fails, or when it can't fly the chosen mode."))
    elif any(x[4] is not None for x in status) and flown:
        rows.insert(0, ("Did it fly the mode that was chosen?", "Yes", "The whole time."))
    if against:
        rows.insert(1 if refused else 0, ("Did the height follow the stick?", "No", " ".join(f"The stick said {'up' if up else 'down'} and the height went {'down' if up else 'up'} from {fmt_rel(a * 1000, base)} to {fmt_rel(b * 1000, base)}.{_passed_on(get('vehicle_local_position_setpoint'), a, b, up)}" for a, b, up in against[:4]) + " This shows that they disagree, not why. The height is the log's own estimate and can be wrong."))
    if fail:
        rows.append(("Did the autopilot step in by itself?", f"Yes, for {fmt_dur(_size(fail) * 1000)}", when(fail) + " It reported that something had failed, such as the radio or the battery."))
    if drifted:
        rows.insert(1 if refused else 0, drift_row(rows_drift, lambda t: fmt_rel(t * 1000, base)))
    if shoved:
        rows.insert(1 if refused else 0, pushed_row(shoved, lambda t: fmt_rel(t * 1000, base)))
    if beside:
        rows.insert(bool(refused) + bool(shoved), held_row(beside, lambda t: fmt_rel(t * 1000, base)))
        sub = f"{sub} {held_note(beside)}"
    if noise:
        rows.append(radio_row(noise, lambda t: fmt_rel(t * 1000, base)))
    streams = from_px4(read_ulog(data, PX4)["rows"])
    cuts, note = look(streams)
    head, sub = answered(cuts, "" if less else note, head, sub, rows, lambda t: fmt_rel(t * 1000, base), lambda us: fmt_dur(us * 1000))
    if less:
        counted_out(rows, less[2], True)
    if less and not cuts:
        head, sub = "This log was changed, or a part of it was lost", f"The recorder's own count of its bytes doesn't fit from {fmt_rel(less[1] * 1000, base)} on. {head}. {sub}"
    inner = held_together(streams, shaken=[(t, math.hypot(*a)) for t, _, a in motion if a], bar=CORRECTS)
    head, sub = fits_inside(inner, rows, lambda t: fmt_rel(t * 1000, base), head, sub)
    copies = pasted([(t, *g, *a) for t, g, a in motion if g and a])
    head, sub = reported(copies, rows, lambda t: fmt_rel(t * 1000, base), head, sub)
    if breaks:
        still = status[-1][2] == 2
        if (still or not flown) and "stops in the air" not in head:  # after the motors are off there is little left to miss
            head = f"{head}. The file breaks off{' with the motors still on' if still else ''}"
        sub = f"{sub} {'The file ends in the middle of a message, at' if u['cut'] else 'The file cannot be read any further than'} {fmt_rel(end * 1000, base)}."
    head, sub = joined(more, out["size"], head, sub, rows)
    simulated = "SITL" in u["info"].get("ver_hw", "").upper()
    if simulated:
        sub = f"This is a simulated flight. {sub}"
        rows.insert(0, SIMULATED)
    plain = {"split": f"Counted by time with the motors on: {', '.join(parts)}." if parts else "", "head": head, "sub": sub, "own": True, "total": total, "start": base + clock, "person": ns(person), "unknown": ns(merged([*unknown, *outside])),
             "silent": ns(silent), "off": ns(without([[start, end]], on)), "hidden": [], "rows": rows, "cant": CANT_SHOW, "sha": out["sha256"], "size": out["size"]}
    return {**out, "autopilot": kind, "clock_ns": clock, "motors_on_ns": flown, "person_ns": P, "autopilot_ns": A, "other_computer_ns": O, "unknown_ns": U, "movement": inner and [{**x, "from": x["from"] * 1000 + clock, "to": x["to"] * 1000 + clock} for x in inner["places"]], "contradictions": len(differ) + (len(switched) if len(switched) > 1 else 0) + 2 * max(len(cuts), bool(less), len(copies)), "copied_over": [{k: x[k] if k in ("readings", "what") else x[k] * 1000 + clock for k in x} for x in copies], "bytes_missing": less and {"from_ns": less[0] * 1000 + clock, "to_ns": less[1] * 1000 + clock, "at_least": less[2]}, "hidden_cuts": described(cuts, streams, clock), "drifted": ns([x[:2] for x in drifted]), "tipped_over": fell and fell * 1000 + clock, "stops_in_the_air": bool(fast), "not_whole": [w for w, x in (("breaks_off", u["cut"] or u["lost"]), ("stops_in_the_air", fast), ("another_log_behind_it", more)) if x], "in_control_then": then, "simulated": simulated, "pushed_in_vain": ns(shoved), "held_while_another_computer_flew": ns(beside), "radio_garbled": [t * 1000 + clock for t in noise], "mode_refused": [[a * 1000 + clock, b * 1000 + clock, title(q), title(g)] for a, b, q, g in refused], "height_against_stick": ns([x[:2] for x in against]), "plain": plain}


def render_flight(d: dict) -> str:
    if d.get("error"):
        return clean(f"UNREADABLE: {d['error']}")
    p = d["plain"]
    L = [f"{d['log']}   {d.get('format', 'PX4')} flight log, {fmt_dur(p['total'])}", "", p["head"].upper(), p["sub"], ""]
    if p["split"]:
        L += [p["split"], ""]
    for q, a, why in p["rows"]:
        L.append(f"{q} {a}{'. ' + why if why else '.'}")
    return "\n".join(map(clean, [*L, "", "What this log can't show:", *(f"  {c}" for c in p["cant"]), "", f"SHA-256 {d['sha256']}"]))
