"""DJI flight records (quaill/dji.py), written here from scratch, with what really happened known. Run: python tests/check_dji.py"""
import pathlib
import random
import random
import struct
import sys
import tempfile

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from quaill.dji import scramble  # noqa: E402
from quaill.flight import check_flight, is_flight_log, render_flight  # noqa: E402
from quaill.said import flight_fits  # noqa: E402

bad = 0
START = 1_550_000_000_000  # ms


def check(name, ok, saw=""):
    global bad
    bad += not ok
    print(("ok:   " if ok else "FAIL: ") + name + ("" if ok else f" ({saw})"))


def record(version, kind, body, first=77):
    if version >= 7:
        body += bytes([(first + kind) & 0xFF])
        key = scramble(first, kind)
        body = bytes([first]) + bytes(x ^ key[i % 8] for i, x in enumerate(body))
    n = len(body)
    if n > 255:  # the length has one byte: the end mark lands inside the content
        body = bytearray(body)
        body[n % 256] = 0xFF
        return bytes([kind, n % 256]) + bytes(body) + b"\0"
    return bytes([kind, n]) + body + b"\xff"


def log(modes, seconds=60, version=8, sticks=None, speed=None, lost=None, high=None, tips=(), hole=None, summary=None, photo=b"", big=False, extra=(), remote=True):
    """modes: [(second, mode, reason)]; sticks, speed, high: second -> (roll, pitch, throttle, yaw) of -1 to 1, m/s, m"""
    out, rounds = b"", 0
    tips = list(tips)
    for k in range(seconds * 10):
        s = k / 10
        if hole and hole[0] <= s < hole[1]:
            continue
        mode, why = next((m, w) for t, m, w in reversed(modes) if t <= s)
        gone = bool(lost and lost[0] <= s < lost[1])
        osd = struct.pack("<2d3h", 0.1, 0.2, int((high(s) if high else 10) * 10), int((speed(s) if speed else 0) * 10), 0) + bytes(8)
        osd += bytes([mode | gone << 7, 0, 0b1110 if s < seconds - 0.15 else 0, 0, 0, 0, 12, why, 0, 0, 0, 0]) + struct.pack("<H", k + 1) + bytes(9)
        out += record(version, 1, osd, k % 256)
        if remote:
            out += record(version, 4, struct.pack("<5H", *(int(1024 + 660 * v) for v in (sticks(s) if sticks else (0, 0, 0, 0))), 1024) + bytes(5), 255 - k % 256)
        while tips and tips[0][0] <= s:
            out += record(version, 9, tips.pop(0)[1].encode() + bytes(8))
        if big and k % 50 == 0:
            out += record(version, 99, bytes(range(256)) + b"abc") + photo
        for kind, body in extra:
            out += record(version, kind, body)
        out += record(version, 5, struct.pack("<2B2fq", 0, 0, 0, 0, (START + k * 100) // (1 if version > 2 else 1000)))
        rounds += 1
    top = max((high(k / 10) if high else 10) for k in range(seconds * 10))
    said = {"lines": rounds, "seconds": seconds - 0.1, "high": top, **(summary or {})}
    details = bytes(83) + struct.pack("<iiq2dfif", said["lines"], 12345, START // (1 if version > 2 else 1000), 0, 0, 100, int(said["seconds"] * (1000 if version > 2 else 1)), said["high"] if version > 2 else 0) + bytes(400)
    details = details[:271] + b"\x18" + details[272:] if version > 5 else details[:277] + b"\x04" + details[278:]
    front = 12 if version < 6 else 100
    return struct.pack("<QHBB", front + len(out), len(details), version, 0) + bytes(front - 12) + out + details


with tempfile.TemporaryDirectory() as d:
    def run(data, name="DJIFlightRecord_2019-02-12_[20-13-20].txt"):
        p = pathlib.Path(d) / name
        p.write_bytes(data)
        assert is_flight_log(p), "not recognised"
        r = check_flight(str(p))
        render_flight(r)
        return r

    near = lambda a, b: abs(a / 1e9 - b) < 0.3
    trip = [(0, 41, 10), (1, 11, 10), (5, 6, 0), (30, 15, 15), (45, 12, 15)]
    rows = lambda r: {x[0]: x[1:] for x in r["plain"]["rows"]}
    for v in (1, 2, 3, 4, 5, 6, 8, 11):
        r = run(log(trip, version=v))
        check(f"version {v}: 25 s a person, 35 s the drone itself", abs(r["person_ns"] / 1e9 - 25) < 1.2 and abs(r["autopilot_ns"] / 1e9 - 34.9) < 1.2 and not r["contradictions"], (r.get("error"), r.get("person_ns"), r.get("plain", {}).get("rows")))
    check("the radio was lost: it went home by itself", r["plain"]["head"] == "The drone went home by itself: the radio signal was lost" and "00:30" in r["plain"]["sub"] and "GPS to Return to home" in r["plain"]["sub"], (r["plain"]["head"], r["plain"]["sub"]))
    check("the date is the app's, and the kind of drone", abs(r["plain"]["start"] / 1e6 - START) < 1 and r["autopilot"] == "DJI Phantom 4 Pro", (r["plain"]["start"], r["autopilot"]))
    r = run(log([(0, 11, 9), (4, 6, 0), (30, 15, 8), (45, 12, 26)]))
    check("home by the button on the remote isn't by itself", not r["changed_by_itself"] and r["asked_to_return"] == 1 and "by a button or the sticks" in rows(r)["Who changed the mode?"][1], rows(r)["Who changed the mode?"])
    r = run(log([(0, 6, 1), (20, 31, 1), (40, 6, 1)]))
    check("an old reason that the drone keeps doesn't count later", not r["changed_by_itself"] and "battery" not in render_flight(r), rows(r)["Who changed the mode?"])
    r = run(log([(0, 6, 0)], lost=(20, 25), tips=[(3, "Strong Interference. Fly with caution."), (22, "Remote__Signal lost.")]))
    check("the radio signal and the app's messages", near(sum(b - a for a, b in r["radio_lost"]), 5) and "00:22: Remote: Signal lost." in rows(r)["What did the app tell the pilot?"][1], rows(r))
    r = run(log([(0, 6, 0), (10, 26, 0)], sticks=lambda s: (0.8 if int(s * 5) % 2 else -0.5, 0, 0, 0) if 30 <= s < 35 else (0, 0, 0, 0)))
    check("a stick moved while the drone tracked something", rows(r)["Did somebody move the stick while the drone flew itself?"][0] == "Found" and "00:29.90" in rows(r)["Did somebody move the stick while the drone flew itself?"][1], rows(r)["Did somebody move the stick while the drone flew itself?"])
    r = run(log([(0, 6, 0)], extra=[(29, bytes(20))]))
    check("HONEST: the remote's sticks are there: nothing about a program", "program" not in r["plain"]["sub"], r["plain"]["sub"])
    r = run(log([(0, 6, 0)], remote=False, extra=[(29, bytes(20))]))
    check("only the app's sticks: a program may have sent them", "A person was in control" in r["plain"]["head"] and "or a program" in r["plain"]["sub"], r["plain"]["sub"])
    r = run(log([(0, 6, 0), (10, 17, 0)]))
    check("stick positions from an app are neither a person nor the drone", "An app was in control" in r["plain"]["head"] and flight_fits(r, "person")[0] != "FITS", r["plain"]["head"])

    # edits
    whole = dict(seconds=60, speed=lambda s: 9.0 if 30 <= s < 45 else 0.0, high=lambda s: 10 + s / 4)
    check("untouched: the summary fits", not run(log(trip, **whole))["contradictions"])
    r = run(log([(0, 41, 10), (1, 11, 10), (5, 6, 0), (45, 12, 11)], **whole))
    check("it travels in GPS mode with nobody at the sticks: said, and nobody accused", r["drifted"] and not r["contradictions"] and "while nobody touched the sticks" in r["plain"]["head"] and "00:3" in r["plain"]["sub"], (r["plain"]["head"], r["plain"]["sub"]))
    r = run(log([(0, 6, 0)], speed=whole["speed"], sticks=lambda s: (0, 0.7, 0, 0) if 29 <= s < 45 else (0, 0, 0, 0)))
    check("a person who steers the same trip: fine", not r["drifted"])
    r = run(log([(0, 6, 0)], speed=whole["speed"], extra=[(29, bytes(14))]))
    check("flown from a phone's screen: the remote's sticks say nothing", not r["drifted"])
    r = run(log([(0, 1, 0)], speed=whole["speed"]))
    check("in Attitude mode a drone drifts: fine", not r["drifted"])
    r = run(log(trip, summary={"seconds": 120, "lines": 1200}))
    check("half of it cut off: the summary doesn't fit", r["contradictions"] and "120 s" in r["plain"]["sub"], r["plain"]["sub"])
    r = run(log(trip, summary={"high": 125.0}))
    check("the heights changed: the summary doesn't fit", r["contradictions"] and "125.0 m" in r["plain"]["sub"], r["plain"]["sub"])
    r = run(log(trip, hole=(20, 40), summary={"lines": 600}))
    check("a piece missing in the middle: said, and nobody accused", not r["contradictions"] and rows(r)["Is part of the flight missing?"][0].startswith("Yes, 20") and "rounds of data" in rows(r)["Is part of the flight missing?"][1], rows(r)["Is part of the flight missing?"])

    # the format's odd corners
    r = run(log(trip, big=True, photo=b"\xff\xd8\xff\xe0" + bytes(300) + b"\xff\xd9"))
    check("records longer than their length can say, and photos in between", not r.get("error") and not r["contradictions"] and near(r["person_ns"], 25), (r.get("error"), rows(r)))
    r = run(log(trip, big=True, photo=b"\xff\xd8\x01\x02"))
    check("two bytes that only look like a photo don't swallow the rest", near(r["person_ns"], 25) and not r["contradictions"], rows(r)["Was the log changed after recording?"])
    new = bytearray(log(trip))
    new[10] = 14
    r = run(bytes(new))
    check("an encrypted log is refused, with the reason", "encrypted" in r.get("error", ""), r.get("error"))
    p = pathlib.Path(d) / "notes.txt"
    p.write_text("Dear diary, today I flew a drone and nobody was hurt. " * 20)
    check("an ordinary text file isn't a flight log", not is_flight_log(p))
    rng, good, crash = random.Random(5), log(trip), None
    for i in range(300):
        b = bytearray(good[: rng.randrange(20, len(good))] if i % 3 == 0 else good)
        for _ in range(rng.choice((1, 20, 400))):
            b[rng.randrange(12 if i % 2 else 0, len(b))] = rng.randrange(256)
        p = pathlib.Path(d) / "x.txt"
        p.write_bytes(bytes(b))
        try:
            render_flight(check_flight(str(p)))
        except Exception as e:  # noqa: BLE001
            crash = f"{type(e).__name__} {e}"
    check("300 damaged files: an answer or a plain refusal, never a crash", crash is None, crash)
    whole = log([(0, 6, 0)], speed=lambda s: 8, high=lambda s: 30, sticks=lambda s: (0.5 + s / 1000, 0, 0, 0))
    r = run(whole)
    check("the motors stopped at the end: not cut off", not r["stops_in_the_air"], r["plain"]["head"])
    front, size, _, _ = struct.unpack_from("<QHBB", whole)
    cut = struct.pack("<QHBB", front - 20_000, size, 8, 0) + whole[12 : front - 20_000] + whole[front:]
    r = run(cut)
    check("the recording stops in the air: who had it, and the summary doesn't fit", r["stops_in_the_air"] and r["in_control_then"] == "person" and r["contradictions"], r["plain"]["head"] + str(r["stops_in_the_air"]))
    dice, hurt = random.Random(5), 0
    for _ in range(20):
        b = bytearray(whole)
        for _ in range(30):
            b[dice.randrange(100, front)] = dice.randrange(256)
        hurt += run(bytes(b))["contradictions"] > 0
    check("30 damaged bytes accuse nobody, 20 times", hurt == 0, hurt)
    whole = log(trip)
    for v in (4, 8, 11):
        b = log(trip, version=v)
        r = run(b[: len(b) * 7 // 10])
        check(f"version {v}, the end of the file missing: known, read as far as it goes, and the headline names it", not r.get("error") and ("stops in the air" in r["plain"]["head"] or "The end of the file is missing" in r["plain"]["head"]) and "a copy that" in r["plain"]["sub"].lower() and r["not_whole"] and r["person_ns"] > 20e9, (r.get("error"), r.get("plain", {}).get("head")))
    b = log(trip, version=6)
    b = struct.pack("<QHBB", *struct.unpack_from("<QHBB", b)) + b[100:]  # some of version 6 begin right after the header
    check("a version 6 without the wide header, cut", is_flight_log(pathlib.Path(d) / "x.txt") if (pathlib.Path(d) / "x.txt").write_bytes(b[: len(b) // 2]) else False)
    check("a whole one isn't called cut", run(whole)["not_whole"] == [])
    odd = pathlib.Path(d) / "notes.txt"
    for text in (b"Bought milk, eggs and bread.\n" * 40, bytes(range(256)) * 8, struct.pack("<QHBB", 5000, 400, 8, 0) + bytes(3000)):
        odd.write_bytes(text)
        check("other .txt files aren't taken for one", not is_flight_log(odd), text[:20])

print("\n" + (f"{bad} FAILED" if bad else "dji ok"))
sys.exit(bool(bad))
