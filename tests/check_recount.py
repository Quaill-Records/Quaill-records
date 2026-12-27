"""python tests/check_recount.py   Flight recorders note how many bytes they wrote. Pieces taken out of logs built here, held against those notes."""
import pathlib, random, struct, sys, tempfile
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
from quaill.ardupilot import CODES, recounted
from quaill.flight import check_flight, read_ulog, render_flight, short_of
bad = 0
def check(n, ok, saw=""):
    global bad; bad += not ok; print("ok:  " if ok else "FAIL:", n, "" if ok else saw)

# ArduPilot: "Bytes" is what was written since the note before
KINDS = {"MSG": (1, "QZ", "TimeUS,Message"), "MODE": (2, "QMBB", "TimeUS,Mode,ModeNum,Rsn"), "ARM": (3, "QBIBB", "TimeUS,ArmState,ArmChecks,Forced,Method"), "DSF": (9, "QIHI", "TimeUS,Dp,Blk,Bytes"), "ATT": (12, "Qff", "TimeUS,Roll,Pitch")}
fmt = lambda t, size, name, form, cols: b"\xa3\x95\x80" + struct.pack("<BB4s16s64s", t, size, name.encode(), form.encode(), cols.encode())
S = {n: struct.Struct("<" + "".join(CODES[x] for x in f)) for n, (_, f, _) in KINDS.items()}
def ardupilot(skip=()):
    """a minute, 50 ATT a second; skip: seconds in which the recorder leaves out its note. Returns the messages, each with its time"""
    out = [(0, fmt(128, 89, "FMT", "BBnNZ", "Type,Length,Name,Format,Columns"))] + [(0, fmt(t, S[n].size + 3, n, f, c)) for n, (t, f, c) in KINDS.items()]
    put = lambda us, n, *v: out.append((us, b"\xa3\x95" + bytes([KINDS[n][0]]) + S[n].pack(us, *v)))
    put(1000, "MSG", b"ArduCopter V4.6.3 (3fc7011a)"); put(2000, "MODE", 5, 5, 1); put(2_000_000, "ARM", 1, 0, 0, 0)
    since = sum(len(b) for _, b in out)
    for k in range(3000):
        us = 2_010_000 + k * 20_000; put(us, "ATT", k / 100, 0.0); since += len(out[-1][1])
        if k % 50 == 49 and k // 50 not in skip: put(us + 5, "DSF", 0, 1, since); since = 0
        elif k % 50 == 49: since = 100  # it began to count again, and nobody saw the note
    put(62_100_000, "ARM", 0, 0, 0, 0); return out
def look(msgs, t):
    p = t / "a.bin"; p.write_bytes(b"".join(b for _, b in msgs)); return check_flight(str(p))
def back(msgs, a, b):
    """a to b (us) cut out, later times moved back"""
    return [(t, m) for t, m in msgs if t < a] + [(t - (b - a), m[:3] + struct.pack("<Q", t - (b - a)) + m[11:]) for t, m in msgs if t >= b]
answer = lambda d, q="changed after": next(r for r in d["plain"]["rows"] if q in r[0])

with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as t:
    t = pathlib.Path(t); A = ardupilot(); d = look(A, t)
    check("untouched: every note fits", d["recount"]["notes"] == 60 and not d["recount"]["less"] and not d["recount"]["more"] and answer(d)[1] == "No bytes missing" and not d["contradictions"], (d.get("error"), d.get("recount")))
    i = next(i for i, (us, _) in enumerate(A) if us > 30_000_000); one = A[:i] + A[i + 1:]; d = look(one, t); n = len(A[i][1])
    check(f"one message of {n} bytes gone: found, with its second", [x[2] for x in d["recount"]["less"]] == [n] and "changed" in d["plain"]["head"] and f"{n} bytes are missing" in answer(d)[2] and d["contradictions"], d["recount"])
    check("the row about missing pieces says the same", answer(d, "missing")[1] == f"Yes, {n} bytes" and "wouldn't show" not in answer(d, "missing")[2], answer(d, "missing"))
    d = look(A[:i] + [A[i]] + A[i:], t); check("one message put in twice", [x[2] for x in d["recount"]["more"]] == [n] and not d["recount"]["less"] and "added" in d["plain"]["head"], d["recount"])
    for a, b in ((30.3, 33.7), (30.3, 30.6), (10.1, 40.9)):
        d = look(back(A, int(a * 1e6), int(b * 1e6)), t); check(f"{b - a:.1f} s cut out and the times moved back", d["recount"]["less"] or d["recount"]["more"], d["recount"])
    d = look(A[:20] + A[21:], t); check("a message gone before the first note", d["recount"]["less"] and d["recount"]["less"][0][0] < d["recount"]["less"][0][1], (d.get("error"), d.get("recount")))
    d = look(ardupilot(skip=range(20, 27)), t); check("notes that the recorder skipped: nobody is accused", not d["recount"]["less"] and not d["recount"]["more"], d["recount"])
    b = [i for i, (_, m) in enumerate(A) if m[2] == 9]; d = look(A[: b[20] + 1] + [(0, m[:3] + struct.pack("<Q", us - 5_000_000) + m[11:]) for us, m in A[b[25] + 1:]], t); check("known miss: a cut exactly from one note to another, times moved back", not d["recount"]["less"] and not d["recount"]["more"])
    check("no notes, or notes without bytes: no answer from this", recounted([]) is None and recounted([{"Dp": 0, "TimeUS": k, "at": 9 * k, "size": 9} for k in range(9)]) is None and recounted([{"Bytes": 0, "TimeUS": k, "at": 9 * k, "size": 9} for k in range(9)]) is None)

    # the recorder writes its note and then sets its count to zero: a raw reading that comes in between is in no count
    RAW = fmt(20, 19, "GYR", "Qff", "TimeUS,X,Y"); one = lambda us: b"\xa3\x95" + bytes([20]) + struct.pack("<Qff", us, 0.0, 0.0)  # noqa: E731
    def quick(where=(), extra=b"", rate=1000, uncounted=1):
        """20 s with a raw reading every 1/rate s; where: notes beside which `uncounted` readings are missing from the count; extra: put in 10 ms after note 5"""
        out = b"".join(m for us, m in A if us < 2_010_000) + RAW; since = len(out)
        for k in range(20 * rate):
            us = 2_010_000 + k * 1_000_000 // rate; out += one(us); since += 19
            if k == 5 * rate + rate // 100: out += extra
            if k % rate == rate - 1:
                n = k // rate; out += b"\xa3\x95\x09" + S["DSF"].pack(us + 5, 0, 1, since - 19 * uncounted * (n in where)); since = 0
        return look([(0, out)], t)
    d = quick(); check("raw readings, all counted: every note fits", d["recount"]["notes"] == 20 and not d["recount"]["more"] and not d["recount"]["missed"] and "to the byte" in answer(d)[2], (d.get("error"), d.get("recount")))
    d = quick((7, 12)); check("readings that the recorder didn't count: nobody is accused, and it is said", not d["recount"]["more"] and len(d["recount"]["missed"]) == 2 and not d["contradictions"] and "would not show" in answer(d)[2] and "to the byte" not in answer(d)[2], (d.get("recount"), answer(d)))
    d = quick((7,), uncounted=9); check("nine at once is more than that explains: still a surplus", len(d["recount"]["more"]) == 1 and not d["recount"]["missed"], d["recount"])
    mode = b"\xa3\x95\x02" + S["MODE"].pack(7_020_000, 3, 3, 2); d = quick(extra=mode); check("a change of mode put in: found all the same", [x[2] for x in d["recount"]["more"]] == [len(mode)] and "added" in d["plain"]["head"], d["recount"])
    d = quick((7,), rate=100); check("the same with a kind that comes only a hundred times a second: a surplus", len(d["recount"]["more"]) == 1 and not d["recount"]["missed"], d["recount"])
    d = quick(extra=one(7_020_000)); check("known miss: one more raw reading put in anywhere", not d["recount"]["more"] and len(d["recount"]["missed"]) == 1, d["recount"])

    # PX4: "total_written_kb" is what had reached the file
    msg = lambda k, b: struct.pack("<Hc", len(b), k) + b
    def ulog(cut=None, first=0.0):
        out = bytearray(b"ULog\x01\x12\x35\x01" + struct.pack("<Q", 0) + msg(b"F", b"vehicle_status:uint64_t timestamp;uint8_t nav_state;uint8_t arming_state;") + msg(b"F", b"logger_status:uint64_t timestamp;float total_written_kb;") + msg(b"A", b"\0" + struct.pack("<H", 0) + b"vehicle_status") + msg(b"A", b"\0" + struct.pack("<H", 1) + b"logger_status"))
        whole = len(out)
        for k in range(6000):
            us = k * 10_000; m = msg(b"D", struct.pack("<HQBB", 0, us, 4, 2) + b"\0" * 400)
            if k % 100 == 50: m += msg(b"D", struct.pack("<HQf", 1, us, first + max(0, whole - 30_000) / 1024))
            whole += len(m)
            if not cut or not cut[0] <= k < cut[1]: out += m
        return bytes(out)
    P = lambda x: short_of(read_ulog(x, {"logger_status": ("total_written_kb",)})["places"])
    check("PX4, untouched: silent", P(ulog()) is None, P(ulog())); r = P(ulog((3000, 3300)))
    check("PX4, 3 s cut: found from the next note on, with at least how much", r and 29_000_000 < r[0] < 30_600_000 and r[1] < 34_000_000 and 80_000 < r[2] < 125_000, r)
    check("PX4, known miss: a cut smaller than what waits in memory", P(ulog((3000, 3050))) is None); check("PX4, counts about another file: not used", P(ulog(first=5000)) is None)
    p = t / "b.ulg"; p.write_bytes(ulog((3000, 3300))); d = check_flight(str(p)); check("PX4, in the report", "changed" in d["plain"]["head"] and d["bytes_missing"]["at_least"] > 80_000 and answer(d, "missing")[1].startswith("Yes, 3") and "bytes are missing" in render_flight(d), d.get("error") or d["plain"]["head"])
    R = random.Random(1); raw, short = b"".join(m for _, m in A), ulog()[:60_000]; crash = []
    for k in range(150):
        x = bytearray(raw if k % 2 else short); [x.__setitem__(R.randrange(len(x)), R.randrange(256)) for _ in range(20)]; p.write_bytes(x)
        try: check_flight(str(p))
        except Exception as e: crash.append(f"{type(e).__name__}: {e}")
    check("damaged files: no crash", not crash, crash[:2])
from quaill.ardupilot import recounted
def notes(lose=(), cut=0):
    """a note every second about the bytes since the last one; a lost note takes its count with it, as in ArduPilot"""
    at, out = 500, []
    for k in range(60):
        since = 500 if not k else 950
        if k not in lose: out.append({"TimeUS": k * 1_000_000 - (cut if lose and k > lose[0] else 0), "Bytes": since, "at": at, "size": 50})
        at += 950 + 50 * (k not in lose)
    return out
r = recounted(notes()); ok = not r["less"] and not r["more"] and not r["bare"]; check("made-up notes fit", ok, r)
r = recounted(notes((20,), 300_000)); check("a third of a second cut out together with the note in it: found", len(r["more"]) == 1 and not r["bare"], r)
r = recounted(notes((20,))); check("one note lost in a full buffer: no accusation, and the place is named", not r["more"] and not r["less"] and r["bare"] == [(19_000_000, 21_000_000)], r)
print("\nrecount ok" if not bad else f"\n{bad} FAILED"); sys.exit(bool(bad))
