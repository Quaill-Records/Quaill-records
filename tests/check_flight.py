"""PX4 flight logs (quaill/flight.py), written here from scratch in the published format. Run: python tests/check_flight.py"""
import contextlib
import io
import json
import random
import struct
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(HERE))
from quaill.cli import main  # noqa: E402
from quaill.engine import run  # noqa: E402
from quaill.flight import check_flight, is_flight_log, render_flight  # noqa: E402

TMP = Path(tempfile.mkdtemp())
bad = 0


def check(name, ok, saw=""):
    global bad
    bad += not ok
    print(("ok:   " if ok else "FAIL: ") + name + ("" if ok else f" ({saw})"))


def msg(kind, body):
    return struct.pack("<Hc", len(body), kind) + body


def write(name, modes, sticks=(), old=False, flags=True, armed=2, skip=(), source=1, extra=b"", lie=None, unarmed=None, manual=None, clock=0, asked=None, lift=None, go=None, kind=1, order=None, radio=None, push=None, tip=None, landed=None):
    asked = asked or (lift and (lambda s: next(n for a, b, n in modes if a <= s < b)))
    """modes: [(from s, to s, nav_state)]; sticks: [(from, to)] when it is being moved; skip: (from, to) without any message;
    asked(s) -> the mode that was chosen; lift(s) -> (throttle stick, climb in m/s)"""
    axes = ("x", "y", "r", "z") if old else ("roll", "pitch", "yaw", "throttle")
    out = b"ULog\x01\x12\x35\x01" + struct.pack("<Q", 5_000_000) + msg(b"B", bytes(40)) + msg(b"I", bytes([16]) + b"char[3] sys_name" + b"PX4")
    out += msg(b"F", b"pair:float a;float b;") + msg(b"F", b"vehicle_status:uint64_t timestamp;pair[2] odd;uint8_t nav_state;uint8_t arming_state;bool failsafe;" + (b"uint8_t nav_state_user_intention;uint8_t vehicle_type;uint16_t failure_detector_status;uint8_t[1] _padding0;" if asked else b"uint8_t[3] _padding0;"))
    out += msg(b"F", b"vehicle_land_detected:uint64_t timestamp;bool landed;") + msg(b"F", b"vehicle_control_mode:uint64_t timestamp;bool flag_control_manual_enabled;bool flag_control_offboard_enabled;bool flag_armed;")
    out += msg(b"F", ("manual_control_setpoint:uint64_t timestamp;" + "".join(f"float {a};" for a in axes) + "uint8_t data_source;" + ("" if old else "bool valid;")).encode())
    out += msg(b"F", b"sensor_gps:uint64_t timestamp;uint64_t time_utc_usec;") + msg(b"F", b"vehicle_local_position:uint64_t timestamp;float vz;bool v_z_valid;float vx;float vy;bool v_xy_valid;") + msg(b"F", b"vehicle_local_position_setpoint:uint64_t timestamp;float vz;") + msg(b"F", b"input_rc:uint64_t timestamp;uint8_t channel_count;uint16_t[18] values;bool rc_lost;")
    for i, n in enumerate((b"vehicle_status", b"vehicle_control_mode", b"manual_control_setpoint", b"sensor_gps", b"vehicle_local_position", b"vehicle_local_position_setpoint", b"input_rc", b"vehicle_land_detected")):
        out += msg(b"A", b"\0" + struct.pack("<H", i) + n)
    end = max(b for _, b, _ in modes)
    for k in range(int(end * 10)):
        s = k / 10
        if any(a <= s < b for a, b in skip):
            continue
        t = 5_000_000 + k * 100_000
        m = next(n for a, b, n in modes if a <= s < b)
        said = lie[2] if lie and lie[0] <= s < lie[1] else m
        if k % 2 == 0:
            out += msg(b"D", struct.pack("<HQ4f2B?", 0, t, 0, 0, 0, 0, said, 1 if unarmed and unarmed[0] <= s < unarmed[1] else armed, False) + (struct.pack("<2BH", asked(s), kind, 1 if tip and s >= tip else 0) if asked else b""))
            if flags:
                out += msg(b"D", struct.pack("<HQ3?", 1, t, m in (0, 1, 2, 6, 10, 15) if manual is None else manual, m == 14, armed == 2))
        v = (0.4 if k % 4 < 2 else -0.3) if any(a <= s < b for a, b in sticks) else 0.0
        v = push(s) if push else v
        out += msg(b"D", struct.pack("<HQ4fB", 2, t, v, 0, 0, lift(s)[0] if lift else 0.5, abs(source)) + (b"" if old else bytes([source > 0])))
        if radio:
            out += msg(b"D", struct.pack("<HQB18H?", 6, t, 18, *(list(radio(s)) + [1500] * 18)[:18], False))
        if lift:
            out += msg(b"D", struct.pack("<HQf?2f?", 4, t, -lift(s)[1], True, 0, 0, True)) + msg(b"D", struct.pack("<HQf", 5, t, -(order(s) if order else lift(s)[0])))
        if go:
            out += msg(b"D", struct.pack("<HQf?2f?", 4, t, 0, True, go(s), 0, True))
        if landed:
            out += msg(b"D", struct.pack("<HQ?", 7, t, landed(s)))
        if clock and k == 50:
            out += msg(b"D", struct.pack("<HQQ", 3, t, clock))
    p = TMP / f"{name}.ulg"
    p.write_bytes(out + extra)
    return str(p)


d = check_flight(write("mission", [(0, 10, 2), (10, 60, 3)], [(1, 9)], clock=1_790_000_000_000_000))
check("the autopilot flew most", d["plain"]["head"].startswith("The autopilot was in control for 49.") and "a person 17%, the autopilot 83%" in d["plain"]["split"], d["plain"]["head"] + d["plain"]["split"])
d = check_flight(write("by_link", [(0, 60, 2)], [(1, 9)], source=2))
check("sticks over a data link: the first lines say that a program may have sent them", "A person was in control" in d["plain"]["head"] and "or from a program" in d["plain"]["sub"], d["plain"]["sub"])
d = check_flight(write("by_radio", [(0, 60, 2)], [(1, 9)]))
check("HONEST: sticks from a radio: nothing of that kind", "program" not in d["plain"]["sub"], d["plain"]["sub"])
d = check_flight(write("mission", [(0, 10, 2), (10, 60, 3)], [(1, 9)], clock=1_790_000_000_000_000))
check("the real date comes from the satellites", abs(d["plain"]["start"] / 1e9 - 1_790_000_000) < 10, d["plain"]["start"])
check("no stick during the mission", ("Did somebody move the stick while the autopilot flew?", "None found", "") in d["plain"]["rows"], d["plain"]["rows"])
d = check_flight(write("nudge", [(0, 10, 2), (10, 60, 3)], [(20, 25)]))
check("a stick moved during the mission", any(a == "Found" and "00:20" in w for _, a, w in d["plain"]["rows"]), d["plain"]["rows"])
d = check_flight(write("garbled", [(0, 10, 2), (10, 60, 3)], [(20, 21)], radio=lambda s: [874] * 12 if 20 <= s < 21 else [1500] * 12))
q = {x[0]: x[1:] for x in d["plain"]["rows"]}
check("all channels of the radio jump: said, and the stick then isn't a person's", q.get("Did the radio work cleanly?", ("",))[0] == "No, garbled 2 times" and q["Did somebody move the stick while the autopilot flew?"][0] == "None found", d["plain"]["rows"])
hard = lambda name, **k: check_flight(write(name, [(0, 10, 2), (10, 40, 3), (40, 60, 2)], [(20, 22)], **k))
d = hard("pushed", push=lambda s: 0.9 if 20 <= s < 22 else 0.0)
check("a stick held far out in a mission: the headline", d["plain"]["head"].startswith("Somebody pushed the stick and the autopilot kept flying, for 1.9") and "thought that they had taken over" in d["plain"]["sub"], d["plain"]["head"] + d["plain"]["sub"])
d = hard("late", push=lambda s: 0.9 if 38 <= s < 42 else 0.0)
check("control came two seconds after the push", "began 2.00 s after the first push" in d["plain"]["sub"] or "began 2.0" in d["plain"]["sub"], d["plain"]["sub"])
check("a stick that rests far out all flight long isn't a push", not hard("resting", push=lambda s: 0.8)["pushed_in_vain"])
check("nor is a bump", not hard("bump", push=lambda s: 0.9 if 20 <= s < 20.3 else 0.0)["pushed_in_vain"])
check("nor a push while a person flies", not hard("own", push=lambda s: 0.9 if 45 <= s < 50 else 0.0)["pushed_in_vain"])
check("nor garbled radio", not hard("noise", push=lambda s: 0.9 if 20 <= s < 22 else 0.0, radio=lambda s: [874] * 12 if 20 <= s < 22 else [1500] * 12)["pushed_in_vain"])
fly = lambda s: 8.0 if 20 <= s < 40 else 0.0
check("a mission at 8 m/s with the sticks at rest: fine", not check_flight(write("honest", [(0, 20, 2), (20, 40, 3), (40, 60, 2)], go=fly, asked=lambda s: 3 if 20 <= s < 40 else 2))["drifted"])
d = check_flight(write("relabeled", [(0, 60, 2)], go=fly, asked=lambda s: 2))
check("the same in Position mode: it travelled with nobody at the sticks, and nobody is accused", d["drifted"] and not d["contradictions"] and "travelled on for 1" in d["plain"]["head"] and "wind" in d["plain"]["sub"], d["plain"]["head"])
check("a person who steers at 8 m/s: fine", not check_flight(write("steers", [(0, 60, 2)], [(18, 40)], go=fly, asked=lambda s: 2))["drifted"])
d = check_flight(write("busy", [(0, 60, 2)], [(1, 59)], radio=lambda s: [1900, 1100, 1900, 1100, 2000] if int(s * 5) % 2 else [1500] * 5))
check("a busy hand moves five channels: nothing to say", not d["radio_garbled"], d["radio_garbled"])
d = check_flight(write("person", [(0, 60, 0)], old=True, source=3))
check("older field names, and a stick over a data link", d["plain"]["head"].startswith("A person was in control") and any(a == "A data link" for _, a, _ in d["plain"]["rows"]), d["plain"])
d = check_flight(write("offboard", [(0, 5, 2), (5, 60, 14)]))
check("another computer is not called software or a person", d["plain"]["head"].startswith("Another computer") and "can't say whether a person" in d["plain"]["sub"] and len(d["plain"]["unknown"]) == 1, d["plain"])
d = check_flight(write("hole", [(0, 60, 3)], skip=[(20, 50)]))
check("a hole is nobody's time", d["unknown_ns"] > 29e9 and d["autopilot_ns"] < 31e9 and d["plain"]["head"].startswith("Who was in control is unknown"), d["plain"]["head"])
d = check_flight(write("lie", [(0, 20, 3), (20, 40, 0), (40, 60, 3)], lie=(20, 40, 3)))
check("a mode edited in one place only", d["plain"]["head"].startswith("This log contradicts itself") and "00:2" in d["plain"]["sub"], d["plain"]["head"])
d = check_flight(write("reused", [(0, 60, 6)]))
check("a mode number with two meanings goes by the control flags", d["person_ns"] > 59e9 and d["contradictions"] == 0, d["plain"]["head"])
d = check_flight(write("reused-blind", [(0, 60, 6)], flags=False))
check("and without them it is unknown", d["unknown_ns"] > 59e9, d["plain"]["head"])
d = check_flight(write("refused", [(0, 20, 2), (20, 26, 1), (26, 40, 2), (40, 44, 1), (44, 60, 2)], asked=lambda s: 2))
check("the autopilot didn't fly the chosen mode, and that comes first", d["plain"]["head"].startswith("The autopilot didn't fly the chosen mode 2 times, for 10.") and "Position was chosen, Altitude was flown" in d["plain"]["sub"] and "A person was in control" in d["plain"]["sub"], d["plain"])
d = check_flight(write("switching", [(0, 20, 2), (20, 60, 3)], asked=lambda s: 2 if s < 19.8 else 3))
check("the moment between choosing and switching is no refusal", d["mode_refused"] == [] and d["plain"]["rows"][0][1] == "Yes", d["plain"]["rows"][0])
check("an older version doesn't log what was chosen: nothing is said", not any("chosen" in q for q, _, _ in check_flight(write("silent", [(0, 60, 2)]))["plain"]["rows"]))
d = check_flight(write("rises", [(0, 60, 2)], lift=lambda s: (-0.9, 3.0) if 20 <= s < 30 else (0.0, 0.0)))
check("the height went up while the stick said down", d["plain"]["head"].startswith("The height went up while the stick said down, for 9.") and "00:20" in d["plain"]["sub"], d["plain"])
check("the autopilot passed the order on: the aircraft is where to look", "didn't follow" in d["plain"]["sub"], d["plain"]["sub"])
d = check_flight(write("overruled", [(0, 60, 2)], lift=lambda s: (-0.9, 3.0) if 20 <= s < 30 else (0.0, 0.0), order=lambda s: 3.0))
check("the autopilot asked for the opposite", "itself asked for something else" in d["plain"]["sub"], d["plain"]["sub"])
d = check_flight(write("plane", [(0, 60, 2)], lift=lambda s: (-0.9, 3.0), kind=2))
check("in a plane that stick asks for speed, not height", d["height_against_stick"] == [], d["plain"]["head"])
d = check_flight(write("obeys", [(0, 60, 2)], lift=lambda s: (-0.9, -2.0) if s % 20 < 10 else (0.9, 2.0)))
check("and when it obeys nothing is said", d["height_against_stick"] == [], d["plain"]["head"])
d = check_flight(write("slows", [(0, 60, 2)], lift=lambda s: (-0.9, 2.0 - 2 * (s % 20 - 10)) if s % 20 >= 10 else (0.9, 2.0)))
check("a stick just turned around is not disobeyed", d["height_against_stick"] == [], d["height_against_stick"])
d = check_flight(write("by hand", [(0, 60, 0)], lift=lambda s: (-0.9, 3.0)))
check("in manual flight the throttle is no climb speed", d["height_against_stick"] == [], d["plain"]["head"])
d = check_flight(write("off", [(0, 60, 0)], armed=1))
check("motors never on", "never switched on" in d["plain"]["head"] and d["plain"]["split"] == "", d["plain"])
d = check_flight(write("cut", [(0, 60, 3)], extra=b"\x50\x00Dabc"))
check("a file that ends in the middle of a message", any("ends in the middle" in w for _, _, w in d["plain"]["rows"]), d["plain"]["rows"])
check("the headline names it, with the motors still on, and no row says that no gap was found", d["plain"]["head"].endswith("The file breaks off with the motors still on") and "No gap found" not in render_flight(d), d["plain"]["head"])


def strict(p):
    with contextlib.redirect_stdout(io.StringIO()):
        return main(["drove", p, "--strict"])


check("and --strict counts it, but not a whole log", strict(d["log"]) == 1 and strict(write("whole log", [(0, 60, 3)])) == 0, strict(d["log"]))
d = check_flight(write("cut after landing", [(0, 60, 3)], armed=1, extra=b"\x50\x00Dabc"))
check("cut before the motors ever ran: the headline names it too", d["plain"]["head"].endswith("The file breaks off"), d["plain"]["head"])
d = check_flight(write("zeros", [(0, 60, 3)], extra=bytes(900)))
check("900 bytes that can't be read at the end: said with the number", "The last 900 bytes" in render_flight(d) and d["not_whole"] == ["breaks_off"], d["plain"]["rows"])
swing = lambda s: 0.9 if 20 <= s < 22 else 0.0  # noqa: E731
row = lambda d, q: next((r[1:] for r in d["plain"]["rows"] if r[0].startswith(q)), ("-", ""))  # noqa: E731
d = check_flight(write("offboard stick", [(0, 5, 2), (5, 60, 14)], [(20, 25)]))
check("a stick moved in Offboard is found, and the mode is named", row(d, "Did somebody move")[0] == "Found" and "in Offboard" in row(d, "Did somebody move")[1], row(d, "Did somebody move"))
d = check_flight(write("offboard push", [(0, 5, 2), (5, 60, 14)], push=swing))
check("held far out in Offboard: a row and a sentence, no headline; the other computer may read the stick", d["plain"]["head"].startswith("Another computer was in control") and "held far out for" in d["plain"]["sub"] and "may read the stick" in row(d, "Was a stick held")[1] and row(d, "Did somebody move")[0] == "Found", d["plain"]["head"])
d = check_flight(write("both", [(0, 10, 2), (10, 40, 3), (40, 70, 14)], push=lambda s: 0.9 if 20 <= s < 22 or 50 <= s < 60 else 0.0))
check("in a mission and in Offboard: each told by itself", "kept flying, for 1.9" in d["plain"]["head"] and "00:50" not in row(d, "Did somebody try")[1] and "00:50" in row(d, "Was a stick held")[1], d["plain"]["head"])
d = check_flight(write("no valid stick", [(0, 5, 2), (5, 60, 3)], [(20, 25)], source=-1))
check("no valid stick position: can't tell, not 'none found'", row(d, "Did somebody move")[0] == "Can't tell", row(d, "Did somebody move"))
from quaill.flight import listened  # noqa: E402
check("a stick recorded for a tenth of the time can't be said to have rested", not listened(range(0, 6_000_000, 100_000), [[0, 60_000_000]]) and listened(range(0, 60_000_000, 100_000), [[0, 60_000_000]]))
d = check_flight(write("unarmed", [(0, 60, 2)], unarmed=(0, 60)))
check("the motors called off in one place only", "whether the motors were on" in d["plain"]["head"] and "damaged bytes can too" in d["plain"]["sub"] and d["contradictions"] > 1, d["plain"]["head"])
d = check_flight(write("external", [(0, 60, 23)], manual=False))
check("an external mode without the stick: another computer", d["plain"]["head"].startswith("Another computer") and not d["contradictions"], d["plain"]["head"])
d = check_flight(write("external with a stick", [(0, 60, 23)], manual=True))
check("an external mode in which the stick counts: unknown, nobody accused, and the two places aren't said to agree", d["unknown_ns"] > 59e9 and not d["contradictions"] and row(d, "Did another computer")[0] == "Can't tell" and "autopilot writes its mode agree" not in render_flight(d), (d["plain"]["head"], d["plain"]["rows"]))
check("without the second place of the mode it says so", "lacks the second place" in render_flight(check_flight(write("one place", [(0, 60, 2)], flags=False))))
a, b = write("first", [(0, 60, 3)]), write("second", [(0, 60, 2)])
Path(a).write_bytes(Path(a).read_bytes() + Path(b).read_bytes())
d = check_flight(a)
check("another log pasted behind: the headline, and only the first is read", d["plain"]["head"].startswith("This file holds more than one log") and d["person_ns"] == 0 and strict(a) == 1, (d["plain"]["head"], d["person_ns"]))
whole = Path(write("whole", [(0, 60, 3)])).read_bytes()
rnd, crashed = random.Random(5), []
for n in range(400):
    b = bytearray(whole)
    for _ in range(rnd.randint(1, 6)):
        b[rnd.randrange(7, len(b) if n % 2 else 900)] = rnd.randrange(256)
    p = TMP / "broken.ulg"
    p.write_bytes(b[: rnd.randrange(8, len(b))] if n % 3 == 0 else b)
    try:
        render_flight(check_flight(str(p)))
    except Exception as e:
        crashed.append(repr(e)[:90])
check("400 damaged files give an answer or a reason, never a crash", not crashed, sorted(set(crashed))[:6])
p = write("cli", [(0, 60, 0)])
check("it is known by its content", is_flight_log(p) and not is_flight_log(__file__))
said = io.StringIO()
with contextlib.redirect_stdout(said):
    code = main(["drove", p, "--json"])
check("quaill drove reads it", code == 0 and json.loads(said.getvalue())["person_ns"] > 59e9, said.getvalue()[-300:])
check("quaill verify says where to go", "quaill drove" in (run(p, "none").error or ""), run(p, "none").error)
d = check_flight(write("tipped", [(0, 20, 2), (20, 40, 3)], [(1, 9)], asked=lambda s: 2 if s < 20 else 3, tip=30))
check("it tipped too far in a mission: the autopilot had it, and no stick moved", d["in_control_then"] == "auto" and "tipped too far, and the autopilot was in control" in d["plain"]["head"] and "00:30" in d["plain"]["sub"] and "didn't move" in d["plain"]["sub"], d["plain"]["head"] + d["plain"]["sub"])
d = check_flight(write("tipped_by_hand", [(0, 40, 2)], [(25, 29)], asked=lambda s: 2, tip=30))
check("the same with a person flying, whose sticks moved", d["in_control_then"] == "person" and "a person was in control" in d["plain"]["head"] and "The sticks moved" in d["plain"]["sub"], d["plain"]["head"])
check("a plane banks that far all the time: nothing said", not check_flight(write("plane", [(0, 40, 2)], asked=lambda s: 2, tip=30, kind=2))["in_control_then"])
d = check_flight(write("aloft", [(0, 20, 2), (20, 40, 3)], asked=lambda s: 2 if s < 20 else 3, go=lambda s: 9, landed=lambda s: False))
check("the recording stops in the air", d["stops_in_the_air"] and d["in_control_then"] == "auto" and "stops in the air" in d["plain"]["head"] and "9 m/s" in d["plain"]["sub"], d["plain"]["head"] + d["plain"]["sub"])
check("it landed first: nothing said", not check_flight(write("down", [(0, 40, 3)], go=lambda s: 9 if s < 30 else 0, landed=lambda s: s > 31))["stops_in_the_air"])
check("the last word is 'not landed', but it stands still: nothing said", not check_flight(write("still", [(0, 40, 3)], go=lambda s: 0, landed=lambda s: False))["stops_in_the_air"])

feels = lambda a, b: msg(b"F", b"sensor_combined:uint64_t timestamp;float[3] gyro_rad;float[3] accelerometer_m_s2;") + msg(b"A", b"\0" + struct.pack("<H", 9) + b"sensor_combined") + b"".join(msg(b"D", struct.pack("<HQ6f", 9, 5_000_000 + k * 100_000, 0, 0, 0, 0, 0, -9.81)) for k in range(a * 10, b * 10))  # noqa: E731
part = lambda d: next(r for r in d["plain"]["rows"] if r[0].startswith("Is part"))  # noqa: E731
d = check_flight(write("mute", [(0, 60, 3)], skip=[(20, 30)], extra=feels(0, 60)))
check("ten seconds without a word on who was in control, while the sensors ran: said just so", "who was in control, 10" in part(d)[1] and "Nothing was recorded" not in part(d)[2] and d["unknown_ns"] > 9e9, (part(d), d["unknown_ns"]))
d = check_flight(write("dumb", [(0, 60, 3)], skip=[(20, 30)]))
check("ten seconds without anything: nothing was recorded", part(d)[1].startswith("Yes, 10") and "Nothing was recorded" in part(d)[2], part(d))

wants = lambda s, source, mode: msg(b"F", b"action_request:uint64_t timestamp;uint8_t action;uint8_t source;uint8_t mode;") + msg(b"A", b"\0" + struct.pack("<H", 10) + b"action_request") + msg(b"D", struct.pack("<HQ3B", 10, 5_000_000 + int(s * 1e6), 5, source, mode))  # noqa: E731
sends = lambda s, outside: msg(b"F", b"vehicle_command:uint64_t timestamp;uint32_t command;bool from_external;") + msg(b"A", b"\0" + struct.pack("<H", 11) + b"vehicle_command") + msg(b"D", struct.pack("<HQI?", 11, 5_000_000 + int(s * 1e6), 176, outside))  # noqa: E731
who = lambda extra: next((r[1:] for r in check_flight(write("who", [(0, 30, 2), (30, 60, 3)], asked=lambda s: 2 if s < 30 else 3, extra=extra))["plain"]["rows"] if r[0].startswith("Who chose")), None)  # noqa: E731
check("the radio's mode switch chose the mission: said", "Position to Mission, by the mode switch on the pilot's radio" in who(wants(29.9, 3, 3))[1], who(wants(29.9, 3, 3)))
check("the radio asked for another mode than the one that was set: not put down to it", who(wants(29.9, 3, 4))[0] == "Can't tell", who(wants(29.9, 3, 4)))
check("a message from outside did it: said", "a message from outside" in who(sends(29.9, True))[1], who(sends(29.9, True)))
check("nothing recorded: nobody is named", who(b"")[0] == "Can't tell" and "isn't recorded" in who(b"")[1], who(b""))

print("\nflight logs ok" if not bad else f"\n{bad} FAILED")
sys.exit(1 if bad else 0)
