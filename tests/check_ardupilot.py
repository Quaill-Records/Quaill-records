"""python tests/check_ardupilot.py   ArduPilot flight logs built here byte by byte, with what really happened known."""
import pathlib
import random
import struct
import sys
import tempfile

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from quaill.ardupilot import CODES  # noqa: E402
from quaill.flight import check_flight, is_flight_log, render_flight  # noqa: E402
from quaill.said import flight_fits  # noqa: E402

bad = 0
KINDS = {"MSG": (1, "QZ", "TimeUS,Message"), "MODE": (2, "QMBB", "TimeUS,Mode,ModeNum,Rsn"), "ARM": (3, "QBIBB", "TimeUS,ArmState,ArmChecks,Forced,Method"), "RCIN": (4, "Q" + "H" * 14, "TimeUS," + ",".join(f"C{i}" for i in range(1, 15))),
         "CTUN": (5, "Qhh", "TimeUS,DCRt,CRt"), "ERR": (6, "QBB", "TimeUS,Subsys,ECode"), "PARM": (7, "QNff", "TimeUS,Name,Value,Default"), "GPS": (8, "QBBIH", "TimeUS,I,Status,GMS,GWk"), "DSF": (9, "QI", "TimeUS,Dp"), "PSCD": (11, "Qf", "TimeUS,DPD"), "EV": (12, "QB", "TimeUS,Id"), "AUXF": (13, "QHBBB", "TimeUS,function,pos,source,result"), "GUIP": (14, "QB", "TimeUS,Type"), "STAT": (15, "QBfBBB", "TimeUS,isFlying,isFlyProb,Armed,Safety,Crash"), "POS": (16, "Qf", "TimeUS,RelHomeAlt"), "RCI2": (17, "QHHHB", "TimeUS,C15,C16,OMask,Flags"), "ODD": (10, "Q?", "TimeUS,X")}


def check(name, ok, saw=""):
    global bad
    bad += not ok
    print(("ok:   " if ok else "FAIL: ") + name + ("" if ok else f" ({saw})"))


def fmt(t, size, name, form, cols):
    return b"\xa3\x95\x80" + struct.pack("<BB4s16s64s", t, size, name.encode(), form.encode(), cols.encode())


def flight(modes, seconds=60, armed=(2, 58), sticks=None, climb=None, errors=(), hole=None, vehicle="ArduCopter V4.6.3 (3fc7011a)", params=(), dropped=0, controller=None, switches=(), orders=None, says=(), state=None, high=60, mask=None):
    """modes: [(second, number, reason)]; sticks and climb: second -> (roll, pitch, throttle, yaw) in us, and (asked, flown) in cm/s"""
    out = [fmt(128, 89, "FMT", "BBnNZ", "Type,Length,Name,Format,Columns")]
    st = {}
    for name, (t, f, c) in KINDS.items():
        s = struct.Struct("<" + "".join(CODES.get(x, "B") for x in f))
        st[name] = (t, s)
        out.append(fmt(t, s.size + 3, name, f, c))
    rows = [(0.0, "MSG", vehicle.encode()), (0.0, "GPS", 0, 3, 1000, 2400), (0.0, "ODD", 1)]
    rows += [(0.01, "PARM", k.encode(), v, v) for k, v in params]
    rows += [(max(t, 0.05), "MODE", n, n, r) for t, n, r in modes]
    rows += [(armed[0], "ARM", 1, 0, 0, 0), (armed[1], "ARM", 0, 0, 0, 0)][: 2 if armed[1] else 1] if armed else []
    rows += [(t, "ERR", s, c) for t, s, c in errors] + [(1.0, "DSF", dropped)] + [(t, "AUXF", 16, pos, whose, 1) for t, pos, whose in switches]
    rows += [(t, "MSG", x.encode()) for t, x in says] + [(i / 10 + 0.02, "GUIP", 0) for i in range(seconds * 10) if orders and orders[0] <= i / 10 < orders[1]] + [(i / 10 + 0.03, "STAT", state(i / 10), 1.0, 1, 0, 0) for i in range(seconds * 10) if state] + [(i / 10 + 0.03, "POS", high) for i in range(seconds * 10) if state]
    rows += [(i / 10 + 0.04, "RCI2", 0, 0, mask(i / 10), 0) for i in range(seconds * 10) if mask]
    if controller:  # seconds in which the height controller works; in the air from 5 to 55
        rows += [(5.0, "EV", 28), *([(55.0, "EV", 18)] if seconds > 55 else [])] + [(i / 10 + 0.01, "PSCD", 1.0) for i in range(seconds * 10) if any(a <= i / 10 < b for a, b in controller)]
    for i in range(seconds * 10):
        t = i / 10
        rows.append((t, "RCIN", *((*(sticks(t) if sticks else ()), *[1500] * 14)[:14])))
        rows.append((t, "CTUN", *(climb(t) if climb else (0, 0))))
    for t, name, *v in sorted(rows, key=lambda x: x[0]):
        if not (hole and hole[0] < t < hole[1]):
            k, s = st[name]
            out.append(b"\xa3\x95" + bytes([k]) + s.pack(int(100e6 + t * 1e6), *v))
    return b"".join(out)


with tempfile.TemporaryDirectory() as d:
    def run(data, name="a.bin"):
        p = pathlib.Path(d) / name
        p.write_bytes(data)
        assert is_flight_log(p)
        r = check_flight(str(p))
        render_flight(r)
        return r

    near = lambda a, b: abs(a / 1e9 - b) < 0.3
    r = run(flight([(0, 0, 1), (10, 5, 1), (30, 3, 1), (50, 6, 4)]))
    check("time split: 28 s a person, 28 s the autopilot, only with the motors on", near(r["person_ns"], 28) and near(r["autopilot_ns"], 28) and near(r["motors_on_ns"], 56) and near(sum(b - a for a, b in r["plain"]["off"]), 4), {k: v for k, v in r.items() if k.endswith("_ns")})
    check("the battery was low: said first, with the time and the modes", r["changed_by_itself"] == 1 and "battery was low" in r["plain"]["head"] and "00:50" in r["plain"]["sub"] and "Auto to Return to launch" in r["plain"]["sub"], (r["plain"]["head"], r["plain"]["sub"]))
    check("the clock comes from the GPS", r["plain"]["start"] == (315_964_800 + 2400 * 604_800 - 18 + 1) * 10**9, r["plain"]["start"])
    r = run(flight([(0, 0, 1), (10, 5, 2)]))
    row = r["plain"]["rows"][0]
    check("a change by the ground station isn't the autopilot's own", r["changed_by_itself"] == 0 and "ground station" in row[2] and "A person was in control" in r["plain"]["head"], row)
    link = lambda r: next((x[1:] for x in r["plain"]["rows"] if x[0].startswith("Where did the stick")), None)
    r = run(flight([(0, 0, 1), (10, 5, 1)], mask=lambda s: 15))
    check("sticks replaced over the data link: not simply the pilot's radio", link(r) and link(r)[0] == "A data link" and "or from a program" in r["plain"]["sub"] and "over the data link" in r["plain"]["rows"][0][2], (r["plain"]["sub"], r["plain"]["rows"][0]))
    r = run(flight([(0, 0, 1), (10, 5, 1), (40, 2, 1)], mask=lambda s: 1 << 6 if s > 30 else 0))
    check("one switch replaced for a while: the sticks are still the radio's", link(r) and link(r)[0] == "A radio control and a data link" and "program" not in r["plain"]["sub"] and "Loiter, by the pilot's radio." in r["plain"]["rows"][0][2], (link(r), r["plain"]["rows"][0]))
    r = run(flight([(0, 0, 1), (10, 5, 1)], mask=lambda s: 0))
    check("HONEST: nothing replaced, nothing said", not link(r) and "data link" not in render_flight(r), link(r))
    r = run(flight([(0, 2, 1)], errors=[(20, 10, 5), (40, 6, 1)]))
    check("a mode asked for and refused, and a low battery reported", len(r["mode_refused"]) == 1 and "refused a mode once" in r["plain"]["head"] and "Loiter was asked for" in r["plain"]["sub"] and "battery low" in render_flight(r), r["plain"]["head"])
    r = run(flight([(0, 5, 1), (30, 3, 1), (38, 0, 1)], armed=(2, 41), errors=[(40.9, 12, 1)]))
    check("a crash: who was in control then, and since when", "reported a crash" in r["plain"]["head"] and "a person was in control" in r["plain"]["head"] and "00:38" in r["plain"]["sub"] and r["in_control_then"] == "person", (r["plain"]["head"], r["plain"]["sub"]))
    r = run(flight([(0, 5, 1), (30, 3, 1), (40, 9, 19)], errors=[(40, 12, 2)]))
    check("a crash after which it switched the mode itself: the mode before counts", "the autopilot was in control" in r["plain"]["head"] and "in Auto" in r["plain"]["sub"], (r["plain"]["head"], r["plain"]["sub"]))
    r = run(flight([(0, 0, 1), (10, 3, 1), (40, 0, 1)], errors=[(50, 12, 1)], controller=[(10, 40)]))
    check("the height controller works in Auto and is silent in Stabilize: nothing to say", not r["contradictions"] and "a person was in control" in r["plain"]["head"], r["plain"]["head"])
    r = run(flight([(0, 0, 1), (10, 3, 1), (40, 9, 1)], errors=[(50, 12, 1)], controller=[(10, 40)]))
    check("the last mode edited from Stabilize to Land, to blame the software: it shows", r["contradictions"] and "contradicts itself" in r["plain"]["head"] and "It says Land" in r["plain"]["sub"] and flight_fits(r, "autonomous")[0] == "THE LOG CAN'T TELL", (r["plain"]["head"], r["plain"]["sub"]))
    r = run(flight([(0, 0, 1), (10, 0, 1), (40, 0, 1)], errors=[(50, 12, 1)], controller=[(10, 40)]))
    check("Auto edited to Stabilize, to blame the pilot: it shows", r["contradictions"] and "It says Stabilize" in r["plain"]["sub"], r["plain"]["head"])
    r = run(flight([(0, 0, 1), (10, 3, 1), (40, 2, 1)]))
    check("a version without that record: nothing to compare, nothing said", not r["contradictions"])
    up = lambda t: (1500, 1500, 1850 if 20 <= t < 26 else 1500, 1500)
    r = run(flight([(0, 2, 1)], sticks=up, climb=lambda t: (200, -180) if 20 <= t < 26 else (0, 0)))
    check("stick up, height down, order passed on", len(r["height_against_stick"]) == 1 and "went down while the stick said up" in r["plain"]["head"] and "passed the order on" in r["plain"]["sub"], r["plain"]["head"])
    r = run(flight([(0, 2, 1)], sticks=up, climb=lambda t: (200, -180) if 20 <= t < 26 else (0, 0), params=[("RC3_REVERSED", 1.0)]))
    check("the same with that stick set to reversed: no complaint", not r["height_against_stick"], r["plain"]["head"])
    r = run(flight([(0, 5, 1)], vehicle="ArduPlane V4.5.7", sticks=up, climb=lambda t: (200, -180)))
    check("a plane's numbers are read as a plane's", "unknown" in r["plain"]["head"] and not r["height_against_stick"] or near(r["person_ns"], 56), r["plain"]["head"])
    r = run(flight([(0, 5, 1), (20, 11, 9)], vehicle="ArduPlane V3.9.2"))
    check("an old version's reason isn't guessed", r["changed_by_itself"] == 0 and "isn't recorded" in render_flight(r), r["plain"]["head"])
    noise = random.Random(1)
    shake = lambda t: (1500 + (300 if t > 35 and int(t * 5) % 2 else 0) + noise.randint(-2, 2), 1500, 1500, 1500)
    r = run(flight([(0, 5, 1), (20, 3, 1)], sticks=shake))
    check("a stick moved in Auto", "Found" in render_flight(r).split("while the autopilot flew?")[1][:8])
    r = run(flight([(0, 5, 1)], hole=(20, 30), dropped=77))
    check("ten seconds missing, and messages dropped", 9 < sum(b - a for a, b in r["plain"]["silent"]) / 1e9 < 11 and "77 messages" in render_flight(r) and near(r["person_ns"], 46), r["plain"]["silent"])
    r = run(flight([(0, 4, 2)]))
    check("Guided is another computer, and doesn't pass for autonomous", near(r["other_computer_ns"], 56) and flight_fits(r, "autonomous")[0] == "THE LOG CAN'T TELL", flight_fits(r, "autonomous"))
    check("a person said, Auto flown", flight_fits(run(flight([(0, 3, 1)])), "person")[0] == "THE LOG DOESN'T FIT THAT")
    r = run(flight([(0, 5, 1)], armed=None))
    check("no word about the motors: the whole log is counted, and it says so", near(r["person_ns"], 59.9) and "whole log is counted" in r["plain"]["sub"] and "doesn't say" in r["plain"]["head"], r["person_ns"])
    r = run(flight([(0, 5, 1)], armed=(70, 71)))
    check("motors never on" , "never switched on" in r["plain"]["head"] or r["motors_on_ns"] < 2e9, r["plain"]["head"])
    r = run(flight([(0, 0, 1), (10, 3, 1), (40, 2, 1)], sticks=lambda t: [2154, 2154, 1511, 1515] + [875] * 8 if 40 <= t < 42 else [1500, 1500, 1511, 1515] + [1500] * 8))
    q = {x[0]: x[1:] for x in r["plain"]["rows"]}
    check("interference changes ten channels and the mode: the pilot isn't blamed", q.get("Did the pilot ask for that mode?", ("",))[0] == "Doubtful" and "may not have come from the pilot" in r["plain"]["sub"] and len(r["radio_garbled"]) == 2, (r["plain"]["sub"], r["radio_garbled"]))
    r = run(flight([(0, 3, 1)], sticks=lambda t: [2000, 2000] + [1500] * 2 + [900] * 8 if 30 <= t < 30.3 else [1500] * 12))
    check("and garbled sticks aren't a person moving them", "No, garbled 2 times" in render_flight(r) and "Did somebody move the stick while the autopilot flew? None found" in render_flight(r), render_flight(r)[:900])
    r = run(flight([(0, 0, 1), (10, 3, 1), (40, 2, 1)], sticks=lambda t: [1900, 1100, 1900, 1100, 2000] if 40 <= t < 45 else [1500] * 5))
    check("the same hand in Position hold isn't an attempt to take over", not r["pushed_in_vain"])
    p = run(flight([(0, 0, 1), (10, 3, 1)], sticks=lambda t: [1950] if 30 <= t < 33 else [1500]))
    check("a stick held far out in Auto: maybe somebody tried to take over", len(p["pushed_in_vain"]) == 1 and "pushed the stick and the autopilot kept flying" in p["plain"]["head"] and "00:30" in p["plain"]["sub"], p["plain"]["head"])
    check("a busy hand, both sticks and a switch at once: no doubt", "Doubtful" not in render_flight(r) and not r["radio_garbled"], r["radio_garbled"])
    r = run(flight([(0, 5, 1)], params=[("SIM_WIND_SPD", 0.0)]))
    check("a simulated flight is called that", r["simulated"] and r["plain"]["sub"].startswith("This is a simulated flight."), r["plain"]["sub"])
    check("no vehicle named: refused, not guessed", "kind of vehicle" in run(flight([(0, 5, 1)], vehicle="hello")).get("error", ""))
    good = flight([(0, 0, 1), (10, 5, 1), (30, 3, 1), (50, 6, 4)])
    broken = bytearray(good)
    broken[len(good) // 2 : len(good) // 2 + 400] = bytes(400)
    r = run(bytes(broken))
    check("400 bytes lost in the middle: read on after them, and said", not r.get("error") and "can't be read" in render_flight(r) and near(r["person_ns"], 28), r.get("error"))
    odd = 0
    for k in range(400):
        b = bytearray(good[: noise.randint(8, len(good))])
        for _ in range(noise.randint(1, 30)):
            i = noise.randrange(8, max(9, len(b)))
            if i < len(b):
                b[i] = noise.randrange(256)
        try:
            run(bytes(b))
        except Exception as e:  # noqa: BLE001
            odd += 1
            print("     ", type(e).__name__, e)
    check("400 damaged files: an answer or a plain refusal, never a crash", not odd, odd)
    r = run(flight([(0, 5, 1), (30, 3, 1)], armed=(2, None), controller=[(5, 55)], seconds=50))
    check("the recording stops in the air", r["stops_in_the_air"] and r["in_control_then"] == "auto" and "stops in the air, and the autopilot was in control" in r["plain"]["head"], r["plain"]["head"])
    r = run(flight([(0, 5, 1), (30, 3, 1)], controller=[(5, 55)]))
    check("it landed and switched off: nothing said", not r["stops_in_the_air"] and r["in_control_then"] is None, r["plain"]["head"])
    asked = lambda r: next(w for q, _, w in r["plain"]["rows"] if q == "Who changed the mode?")  # noqa: E731
    for whose, words in ((1, "by a switch on the pilot's radio"), (3, "by the ground station or an app"), (5, "by a script on board")):
        r = run(flight([(0, 5, 1), (30, 3, 53)], switches=[(12, 2, 4), (29.99, 2, whose)]))
        check(f"a switch changed the mode, and the log says whose: {words}", words in asked(r), asked(r))
    r = run(flight([(0, 5, 1), (30, 3, 53)]))
    check("without that list: most likely the radio's, and never the flight itself", "most likely on the pilot's radio" in asked(r) and "flight itself" not in asked(r), asked(r))
    row = lambda r, q: next((x[1:] for x in r["plain"]["rows"] if x[0].startswith(q)), ("-", ""))  # noqa: E731
    r = run(flight([(0, 0, 1), (10, 5, 1), (40, 0, 1)], orders=(10, 40)))
    check("Guided edited to Loiter, to blame the pilot: another computer's orders stay in the log", r["contradictions"] and "It says Loiter" in r["plain"]["sub"] and "GUIP" in r["plain"]["sub"], (r["plain"]["head"], r["plain"]["sub"]))
    for n in (3, 4, 23):
        r = run(flight([(0, 0, 1), (10, n, 1), (40, 0, 1)], orders=(10, 40.3)))
        check(f"such orders in mode {n}, and a last one just after it: nothing to say", not r["contradictions"], r["plain"]["head"])
    lost = [(30.02, "RC Long Failsafe On: RTL")]
    plane = lambda n, why, **k: run(flight([(0, 5, 1), (30, n, why)], vehicle="ArduPlane V4.5.7", says=lost, **k))  # noqa: E731
    r = plane(11, 3)
    check("the radio was lost, and the record and the text agree", not r["contradictions"] and "radio signal was lost" in r["plain"]["head"], r["plain"]["head"])
    r = plane(11, 1)
    check("the reason edited to the pilot: the autopilot's own text is against it", r["contradictions"] and "who changed the mode" in r["plain"]["head"] and "the pilot asked for Return to launch" in r["plain"]["sub"] and "in the same moment" in r["plain"]["sub"], (r["plain"]["head"], r["plain"]["sub"]))
    r = plane(5, 3)
    check("the mode edited too", r["contradictions"] and "has Fly by wire A" in r["plain"]["sub"], r["plain"]["sub"])
    r = run(flight([(0, 5, 1), (30, 9, 6)], says=[(30.02, "EKF Failsafe: changed to LAND Mode"), (40, "Radio Failsafe Cleared")]))
    check("a copter's text that agrees", not r["contradictions"], r["plain"]["head"])
    push = lambda t: (1500, 1950, 1500, 1500) if 30 <= t < 33 else (1500,) * 4  # noqa: E731
    r = run(flight([(0, 5, 1), (10, 11, 1)], vehicle="ArduPlane V4.5.7", sticks=push, params=[("STICK_MIXING", 1.0)]))
    check("a plane in which the stick steers along: not 'the autopilot kept flying'", "steered along" in r["plain"]["head"] and "nudges it at most" not in render_flight(r) and "not steer" not in render_flight(r), render_flight(r)[:700])
    r = run(flight([(0, 5, 1), (10, 11, 1)], vehicle="ArduPlane V4.5.7", sticks=push, params=[("STICK_MIXING", 0.0)]))
    check("and one in which it doesn't", "pushed the stick and the autopilot kept flying" in r["plain"]["head"], r["plain"]["head"])
    r = run(flight([(0, 0, 1), (10, 4, 2)], sticks=shake))
    check("a stick moved in Guided is found, and the mode is named", row(r, "Did somebody move")[0] == "Found" and "in Guided" in row(r, "Did somebody move")[1], row(r, "Did somebody move"))
    r = run(flight([(0, 0, 1), (10, 4, 2)], sticks=push))
    check("held far out in Guided: a row and a sentence, no headline; the other computer may read the stick", "Another computer was in control" in r["plain"]["head"] and "held far out for" in r["plain"]["sub"] and not r["pushed_in_vain"] and any("while another computer flew" in x[0] and "ordinary flying" in x[2] for x in r["plain"]["rows"]), r["plain"]["head"])
    land = lambda t, why: run(flight([(0, 0, 1), (10, 5, 1), (20, 6, 5), (30, 5, why)], says=[(29.9, "EKF Failsafe: changed to RTL Mode")]))
    check("a pilot who leaves Return right after the autopilot's text contradicts nothing", not land(30, 1)["contradictions"], land(30, 1)["plain"]["head"])
    r = run(flight([(0, 5, 1)], vehicle="ArduPlane V4.5.7", armed=None, state=lambda t: t > 10))
    check("a plane's log that ends in the air, with no word of the motors but its own state", r["stops_in_the_air"] and "stops in the air" in r["plain"]["head"] and r["not_whole"] == ["stops_in_the_air"], r["plain"]["head"])
    check("one that has just touched down, while the autopilot still thinks it flies: a simulated flight ended so", not run(flight([(0, 5, 1)], vehicle="ArduPlane V4.5.7", armed=(2, None), state=lambda t: t > 10, high=0.2))["stops_in_the_air"])
    check("one that stands at the end", not run(flight([(0, 5, 1)], vehicle="ArduPlane V4.5.7", armed=(2, None), state=lambda t: 10 < t < 50))["stops_in_the_air"])
    r = run(flight([(0, 3, 1)]) + flight([(0, 11, 1)], vehicle="ArduPlane V4.5.7"))
    check("another aircraft's log pasted behind: the headline, and only the first is read", r["plain"]["head"].startswith("This file holds more than one log") and r["not_whole"] == ["another_log_behind_it"] and "Drift" not in render_flight(r) and near(r["autopilot_ns"], 56), (r["plain"]["head"], r["autopilot_ns"]))
    r = run(flight([(0, 5, 1), (30, 3, 200)]))
    check("a reason from the future isn't guessed at", "doesn't know (reason 200)" in asked(r), asked(r))

print("\nardupilot ok" if not bad else f"\n{bad} FAILED")
sys.exit(1 if bad else 0)
