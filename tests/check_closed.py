"""A piece cut out of a flight, the times closed again: the battery, the GPS clock, the attitude and the position give it away. python tests/check_closed.py"""
import math
import pathlib
import random
import struct
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
from quaill.checks.closed import _quaternion, answered, closed_cuts, look
from quaill.checks.closed_dji import rounds_missing

bad = 0


def check(name, ok, saw=""):
    global bad
    bad += not ok
    print("ok:  " if ok else "FAIL:", name, "" if ok else saw)


def flight(seconds=60, seed=1, satellites=None):
    """a made-up aircraft that turns, tilts and travels; every stream has noise. satellites: (from s, by s): the receiver's clock and the position jump, nothing is missing"""
    r, S = random.Random(seed), {k: [] for k in ("att", "gyro", "pos", "hgt", "bat", "gps")}
    at = lambda t: (0.2 * math.sin(0.9 * t), 0.15 * math.cos(0.7 * t), 0.4 * t)
    used, n = 0.0, seconds * 100
    for i in range(n):
        t, us = i / 100, i * 10_000
        roll, pitch, yaw = at(t)
        dr, dp, dy = 0.18 * math.cos(0.9 * t), -0.105 * math.sin(0.7 * t), 0.4
        body = (dr - dy * math.sin(pitch), dp * math.cos(roll) + dy * math.sin(roll) * math.cos(pitch), -dp * math.sin(roll) + dy * math.cos(roll) * math.cos(pitch))
        S["gyro"].append((us, *(x + r.gauss(0, 0.002) for x in body)))
        amps = 15 + 3 * math.sin(t)
        used += amps / 360
        off = satellites and t >= satellites[0] and satellites[1] or 0
        if i % 2 == 0:
            S["att"].append((us, _quaternion(roll, pitch, yaw), 0))
        if i % 10 == 0:
            S["pos"].append((us, 8 * math.sin(0.5 * t) + 4 * off + r.gauss(0, 0.002), 3 * t + r.gauss(0, 0.002), 4 * math.cos(0.5 * t), 3.0, 0))
            S["hgt"].append((us, 5 * math.sin(0.4 * t) + r.gauss(0, 0.002), 2 * math.cos(0.4 * t), 0))
        if i % 20 == 0:
            S["bat"].append((us, amps, used))
            S["gps"].append((us + r.randrange(3000), 1_700_000_000_000_000 + us + int(off * 1e6)))
    return S


def cut(S, a, length, close=True):
    a, b = int(a * 1e6), int((a + length) * 1e6)
    return {k: [x if x[0] < a else (x[0] - (b - a) * close, *x[1:]) for x in v if not a <= x[0] < b] for k, v in S.items()}


check("untouched flights: nothing", not any(closed_cuts(flight(seed=k)) for k in range(6)))
for length in (0.5, 1, 3, 10):
    f = closed_cuts(cut(flight(), 30, length))
    check(f"{length} s taken out, times closed: found at its place, with its length", len(f) == 1 and abs(f[0]["from"] / 1e6 - 30) < 0.5 and abs(f[0]["seconds"] - length) < 0.1, f)
check("a gap that the clock shows isn't called hidden", not closed_cuts(cut(flight(), 30, 3, close=False)))
no = {k: v if k != "gps" else [] for k, v in flight().items()}
f = closed_cuts(cut(no, 30, 3))
check("without a GPS clock the battery shows it", len(f) == 1 and "battery" in f[0]["who"] and abs(f[0]["seconds"] - 3) < 0.5, f)
check("a receiver that finds its satellites again moves its clock and the position, and accuses nobody", not closed_cuts(flight(satellites=(30, 2))), closed_cuts(flight(satellites=(30, 2))))
f = closed_cuts(cut(cut(flight(), 40, 2), 15, 1))
check("two cuts", [round(c["seconds"]) for c in f] == [1, 2], f)
bare = {**cut(flight(), 30, 3), "bat": [], "gps": []}
cuts, note = look(bare)
check("neither battery nor GPS: says that it can't be seen", not cuts and "wouldn't show" in note, note)
rows = [("Was the log changed after recording?", "Can't tell", "Not sealed."), ("Is part of the flight missing?", "No gap found", "There is no silence longer than two seconds.")]
cuts, note = look(cut(flight(), 30, 3))
head, sub = answered(cuts, note, "A person flew", "The whole time.", rows, lambda t: f"{t / 1e6:.0f} s", lambda us: f"{us / 1e6:.1f} s")
check("the report says it first, and doesn't say who or why", head.startswith("About 3.0 s are missing") and "not who removed it" in sub and rows[1][1] == "It contradicts itself" and rows[2][1] == "Yes, about 3.0 s", (head, sub, rows))
full = look(flight())[1]
check("a flight with everything in it: the clock was held against it, nearly everywhere", "without a jump" in full and "could only" not in full, full)
few = {**flight(), "att": [], "gps": [], "pos": [], "hgt": []}
check("only a battery: nothing to hold it against, so the report doesn't say that all is well", look(few) == ([], look(few)[1]) and "wouldn't show" in look(few)[1], look(few))
rare = {k: v[::400] for k, v in flight().items()}
check("records too far apart: the same", "without a jump" not in look(rare)[1] and "wouldn't show" in look(rare)[1], look(rare))
half = flight()
half["gps"], half["att"], half["pos"], half["hgt"] = (([r for r in half[k] if r[0] < 25e6]) for k in ("gps", "att", "pos", "hgt"))
check("only the first part can be judged: the report says how much", "could only be checked in" in look(half)[1], look(half))
check("empty streams", look({k: [] for k in no})[0] == [] and closed_cuts({k: v[:3] for k, v in no.items()}) == [])


def rounds(seconds=90, gone=None, late=None):
    """a made-up DJI flight, ten rounds a second. gone: (from s, s) cut out with the app's clock closed; late: (from s, s) the radio is slow and the rounds arrive in a bunch"""
    out = []
    for i in range(seconds * 10):
        t = i / 10
        if gone and gone[0] <= t < sum(gone):
            continue
        app = t - (gone[1] if gone and t >= sum(gone) else 0)
        if late and late[0] <= t < sum(late):
            app = sum(late) + (t - late[0]) / 100
        b = bytearray(44)
        struct.pack_into("<2d4h", b, 0, 0.8 + 6 * t / 6_371_000 / math.cos(0.7), 0.7, 300 + round(10 * math.sin(t)), 0, 60, round(-10 * math.cos(t)))
        struct.pack_into("<H", b, 42, i)
        out.append((int(1.7e15 + app * 1e6), bytes(b)))
    return out


check("DJI, untouched: nothing", not rounds_missing(rounds()))
for s in (1, 3):
    f = rounds_missing(rounds(gone=(40, s)))
    check(f"DJI, {s} s of rounds gone and the app's clock closed: found", len(f) == 1 and abs(f[0]["seconds"] - s) < 0.3 and abs(f[0]["from"] / 1e6 - 1.7e9 - 40) < 1.5, f)
check("DJI, rounds that only arrive late: nothing", not rounds_missing(rounds(late=(40, 3))), rounds_missing(rounds(late=(40, 3))))
x = rounds()
x[450] = (x[450][0], x[450][1][:42] + b"\xff\xff")
check("DJI, one damaged count: nothing", rounds_missing(x) == [], rounds_missing(x))
check("DJI, too short to say", rounds_missing(rounds(seconds=3)) == [])
print("\nclosed", "FAILED" if bad else "ok")
sys.exit(bool(bad))
