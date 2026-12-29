"""python tests/check_stated.py   Messages taken out of an ordinary log, seen by the recorder's own numbering and counts."""
import pathlib, sqlite3, sys, tempfile
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
from quaill.engine import run
from quaill.plain import facts
from quaill.report import drove_json, render_drove
from quaill.said import log_fits
bad = 0
def check(n, ok, saw=""):
    global bad; bad += not ok; print("ok:  " if ok else "FAIL:", n, "" if ok else saw)
NS, T0 = 10**9, 1_700_000_000 * 10**9

def db3(p, edit=(), key="id INTEGER PRIMARY KEY"):
    """60 s: /odom ten times a second, /note once a second"""
    p.parent.mkdir(parents=True, exist_ok=True); p.unlink(missing_ok=True); con = sqlite3.connect(p)
    con.execute("CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT NOT NULL, type TEXT NOT NULL, serialization_format TEXT NOT NULL, offered_qos_profiles TEXT NOT NULL)")
    con.execute(f"CREATE TABLE messages({key}, topic_id INTEGER NOT NULL, timestamp INTEGER NOT NULL, data BLOB NOT NULL)")
    con.executemany("INSERT INTO topics VALUES (?, ?, 'std_msgs/msg/String', 'cdr', '')", [(1, "/odom"), (2, "/note")])
    con.executemany("INSERT INTO messages(topic_id, timestamp, data) VALUES (?, ?, ?)", sorted([(1, T0 + k * NS // 10, b"\0\1\0\0" + bytes(300)) for k in range(600)] + [(2, T0 + k * NS + 5, b"\0\1\0\0" + bytes(4)) for k in range(60)], key=lambda r: r[1]))
    con.commit()
    for e in edit: con.execute(e); con.commit()
    con.close(); return p
def meta(d, odom=600, note=60, storage="sqlite3", name="x.db3"):
    row = lambda t, n: f"    - topic_metadata:\n        name: {t}\n        type: std_msgs/msg/String\n        serialization_format: cdr\n        offered_qos_profiles: \"\"\n      message_count: {n}\n"
    (d / "metadata.yaml").write_text(f"rosbag2_bagfile_information:\n  version: 5\n  storage_identifier: {storage}\n  duration:\n    nanoseconds: 59900000000\n  starting_time:\n    nanoseconds_since_epoch: {T0}\n  message_count: {odom + note}\n  topics_with_message_count:\n{row('/odom', odom)}{row('/note', note)}  compression_format: \"\"\n  compression_mode: \"\"\n  relative_file_paths:\n    - {name}\n", encoding="utf-8")
def look(p):
    r = run(str(p), "none", ""); return r, {f.code: f for f in r.format_findings if f.code != "MESSAGE_UNPARSEABLE"}  # the messages here are made up
at = lambda a, b: f"timestamp >= {T0 + a * NS} AND timestamp < {T0 + b * NS}"

with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as t:
    t = pathlib.Path(t); p = t / "a.db3"
    r, F = look(db3(p)); check("a whole log: nothing said", not F and not r.log.gone and not r.log.freed, F)
    r, F = look(db3(p, [f"DELETE FROM messages WHERE {at(20, 25)}"])); f = F.get("MESSAGES_TAKEN_OUT")
    check("five seconds deleted: found, with the place and the number", f and f.severity == "fail" and "55 messages were taken out" in f.message and "00:19.90" in f.message and "5.1 s have nothing" in f.message and r.exit_code == 1, f)
    check("and it is in every report", "taken out" in render_drove(r) and any(x["code"] == "MESSAGES_TAKEN_OUT" for x in drove_json(r)["facts"]) and "was changed" in str(facts(r)), render_drove(r))
    r, F = look(db3(p, [f"DELETE FROM messages WHERE {at(20, 25)}", "VACUUM"])); check("tidied up afterwards: still found", "MESSAGES_TAKEN_OUT" in F and not r.log.freed)
    r, F = look(db3(p, ["DELETE FROM messages WHERE topic_id = 1 AND id = 300"])); check("one single message", "1 message was taken out" in F["MESSAGES_TAKEN_OUT"].message and F["MESSAGES_TAKEN_OUT"].severity == "fail", F)
    r, F = look(db3(p, ["DELETE FROM messages WHERE topic_id = 1 AND id % 11 != 0"])); f = F["MESSAGES_TAKEN_OUT"]; check("a topic thinned out all through: a smaller copy, not a crime", f.severity == "warn" and "smaller copy" in f.message and r.exit_code == 0, f)
    check("and who drove is still answered", "was changed" not in str(facts(r)) and "messages were taken out" in str(facts(r)))
    r, F = look(db3(p, ["DELETE FROM messages WHERE topic_id = 1 AND id % 11 != 0", f"DELETE FROM messages WHERE {at(30, 40)}"])); check("a smaller copy with ten seconds gone too", F["MESSAGES_TAKEN_OUT"].severity == "fail" and "00:3" in F["MESSAGES_TAKEN_OUT"].message or "00:29" in F["MESSAGES_TAKEN_OUT"].message, F)
    r, F = look(db3(p, [f"DELETE FROM messages WHERE {at(0, 10)}"])); check("the beginning", "before the first one" in F["MESSAGES_TAKEN_OUT"].message, F)
    r, F = look(db3(p, [f"DELETE FROM messages WHERE {at(40, 60)}"])); check("the end leaves no hole, but emptied pages", "MESSAGES_TAKEN_OUT" not in F and "DATABASE_HAD_MORE" in F, F)
    r, F = look(db3(p, [f"DELETE FROM messages WHERE {at(40, 60)}", "VACUUM"])); check("known miss: the end cut off and tidied, no other file", not F, F)
    r, F = look(db3(p, [f"DELETE FROM messages WHERE {at(20, 25)}", "UPDATE messages SET id = (SELECT count(*) FROM messages b WHERE b.id <= messages.id)", "VACUUM"])); check("known miss: numbered again", "MESSAGES_TAKEN_OUT" not in F, F)
    r, F = look(db3(p, [f"DELETE FROM messages WHERE {at(20, 25)}"], key="id TEXT")); check("a table that isn't the recorder's isn't judged", "MESSAGES_TAKEN_OUT" not in F)
    b = t / "bag"; db3(b / "x.db3"); meta(b); r, F = look(b); check("a whole bag: nothing said", not F and not r.error, (F, r.error))
    db3(b / "x.db3", [f"DELETE FROM messages WHERE {at(40, 60)}", "VACUUM"]); r, F = look(b); check("the end cut off and tidied: the bag's own list gives it away", "/odom: 600 stated, 400 here" in F["COUNTS_DIFFER"].message, F)
    db3(b / "x.db3"); meta(b); y = (b / "metadata.yaml").read_text(); i = y.index("    - topic_metadata:"); k = y.index("    - topic_metadata:", i + 5); (b / "metadata.yaml").write_text(y[:i] + y[k:]); r, F = look(b)
    check("a topic taken out of metadata.yaml only: its messages are read all the same, and it's said", r.log.topic_counts["/odom"] == 600 and "/odom (600 messages)" in F["NOT_IN_ITS_OWN_LIST"].message and r.log.start <= T0, F)
    for old in ("type: std_msgs/msg/String", "serialization_format: cdr"):
        (b / "metadata.yaml").write_text(y.replace(old, old.split()[0] + " other/msg/Thing", 1)); r, F = look(b)
        check(f"{old} changed in metadata.yaml only: read all the same, and said", r.log and r.log.topic_counts["/odom"] == 600 and "/odom" in F["NOT_IN_ITS_OWN_LIST"].message, r.error or F)
    meta(b)
    db3(b / "x.db3"); (b / "metadata.yaml").write_text((b / "metadata.yaml").read_text().replace("message_count: 60\n", "message_count: many\n").replace("name: /odom", "name: [1]")); r, F = look(b); check("counts that aren't numbers: no crash", "COUNTS_DIFFER" not in F, (F, r.error))
    from mcap.writer import Writer
    def mc(p, n, more=0, lib="libmcap 1.3.0"):
        with p.open("wb") as h:
            w = Writer(h); w.start(profile="ros2", library=lib); c = [w.register_channel(topic="/odom", message_encoding="json", schema_id=0) for _ in range(2)]
            for k in range(n): w.add_message(c[k % 2], T0 + k * NS // 10, b"{}", T0 + k * NS // 10)
            w._Writer__statistics.channel_message_counts[c[0]] += more; w.finish()
    q = t / "m.mcap"; mc(q, 300); r, F = look(q); check("a whole MCAP, one topic on two channels: nothing said", "COUNTS_DIFFER" not in F, F)
    mc(q, 300, 40); r, F = look(q); check("an MCAP whose summary counts 40 more", "/odom: 340 stated, 300 here" in F["COUNTS_DIFFER"].message and F["COUNTS_DIFFER"].severity == "warn", F)
    mc(q, 300, lib="mcap-python/1.6.0"); r, F = look(q); check("a ROS 2 log written by a script: said, not accused", "probably a copy" in F["WRITTEN_BY_A_SCRIPT"].message and r.exit_code == 0 and "probably a copy" in str(facts(r)), F)
    r, F = look(p); check("and not said of a recorder's own file", "WRITTEN_BY_A_SCRIPT" not in F)

# ROS 1: every sender numbers its own messages
import struct
from rosbags.rosbag1 import Writer as Bag
HEAD = "Header header\nfloat64 x\n================================================================================\nMSG: std_msgs/Header\nuint32 seq\ntime stamp\nstring frame_id\n"
def bag(p, keep=lambda topic, s: True, move=lambda ns: ns, number=lambda topic, n: n, plain=False, late=lambda ns: 0, stamped=True):
    """late: how long after it was sent each message was recorded, before anybody changed anything. a minute of /odom (50 a second), /imu (100) and /joy (20); numbers begin at different values"""
    p.unlink(missing_ok=True); ev = sorted((k * NS // hz, topic, k + 7 * hz) for topic, hz in (("/odom", 50), ("/imu", 100), ("/joy", 20)) for k in range(60 * hz))
    w = Bag(p); w.chunk_threshold = 20_000  # small blocks, so that half a file still holds some
    with w:
        c = {t: w.add_connection(t, "demo_msgs/msg/X", msgdef="float64 x\n" * 4 if plain else HEAD, md5sum="0" * 32) for t in ("/odom", "/imu", "/joy")}
        for ns, topic, n in ev:
            if keep(topic, ns / NS): w.write(c[topic], T0 + move(ns), struct.pack("<IIIId", number(topic, n), *(divmod(T0 + ns - late(ns) - 2_000_000 - 300_007 * (n % 5), NS) if stamped else (0, 0)), 0, 1.0) + b"\0" * 8)
    return p
with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as t:
    p = pathlib.Path(t) / "a.bag"; r, F = look(bag(p)); check("ROS 1, a whole bag: nothing said", not F and not r.log.skips, F)
    out = lambda topic, s: not 20 <= s < 22; back = lambda ns: ns - 2 * NS if ns >= 22 * NS else ns
    r, F = look(bag(p, out, back)); f = F.get("PIECE_CUT_OUT"); check("two seconds cut out and the times moved back: found, how much and where", f and f.severity == "fail" and "about 2.0 s at 00:19.9" in f.message and "3 senders skip 340 numbers" in f.message and r.exit_code == 1, F or r.log.skips)
    check("and it is in every report", "A piece was cut out" in str(facts(r)) and "Yes, about 2.0 s" in str(facts(r)) and not facts(r)["timeline"] and "THIS LOG WAS CHANGED. A piece" in render_drove(r).split("CAN'T TELL")[0] and any(x["code"] == "PIECE_CUT_OUT" for x in drove_json(r)["facts"]))
    soft = lambda F, r: "PIECE_CUT_OUT" not in F and F["PIECE_MAY_BE_GONE"].severity == "warn" and "lost its connection" in F["PIECE_MAY_BE_GONE"].message and r.exit_code == 0 and "THIS LOG WAS CHANGED" not in render_drove(r) and "MESSAGES MAY BE MISSING" in render_drove(r) and log_fits(r, "autonomous")[0] == "THE LOG CAN'T TELL" and facts(r)["rows"][0][1] == "Maybe" and "Yes, about" in facts(r)["rows"][1][1]
    r, F = look(bag(p, lambda topic, s: not 20 <= s < 24, lambda ns: ns - 3 * NS // 2 if ns >= 24 * NS else ns)); check("a lost connection, and the recorder's clock set back meanwhile: maybe, with the innocent causes", soft(F, r), F)
    r, F = look(bag(p, out, back, late=lambda ns: 2 * NS)); check("messages two seconds old, then the backlog is dropped: maybe", soft(F, r), F)
    r, F = look(bag(p, out, back, stamped=False)); check("no times from the senders to tell them apart: maybe", soft(F, r), F)
    jump = lambda ns: ns + 14 * 3600 * NS if ns >= 40 * NS else ns
    r, F = look(bag(p, move=jump)); d = facts(r); check("the clock is set forward by 14 hours, and nothing is missing", "run on without a hole" in F["CLOCK_WAS_SET"].message and d["rows"][1][1] == "No gap found" and "it was set then" in d["rows"][1][2] and not d["silent"] and d["total"] < 61 * NS, (F, d["rows"][1], d["head"]))
    r, F = look(bag(p, late=lambda ns: -2 * NS if ns >= 30 * NS else 0)); f = F.get("CLOCK_WAS_SET"); check("the robot's clock is set forward while another computer records, every number is there: said, and no cut", f and "2.0 s at 00:30" in f.message.replace("00:29.9", "00:30") and "STAMPS_STEP_AHEAD" not in F and "CUT OUT" not in render_drove(r), F)
    r, F = look(bag(p, lambda topic, s: not 30 <= s < 32, lambda ns: ns - 2 * NS if ns >= 32 * NS else ns, number=lambda topic, n: n // 2 if topic == "/joy" else n)); check("the same step where numbers are missing is no clock", "CLOCK_WAS_SET" not in F and ("PIECE_CUT_OUT" in F or "STAMPS_STEP_AHEAD" in F), F)
    r, F = look(bag(p, lambda topic, s: topic == "/joy" or s < 20 or s > 40, number=lambda topic, n: n if topic == "/joy" or n < {"/odom": 1350, "/imu": 2700}[topic] else n - {"/odom": 1000, "/imu": 2000}[topic])); check("two senders pause and another goes on: no clock was set", "CLOCK_WAS_SET" not in F, F)
    r, F = look(bag(p, lambda topic, s: not 40 <= s < 41, jump)); check("the same with a second lost there: still a silence", "CLOCK_WAS_SET" not in F and facts(r)["silent"], F)
    whole = bag(p).read_bytes(); p.write_bytes(whole[: len(whole) // 2]); r, F = look(p)
    check("a bag that breaks off in the middle: said in every report", ("Is part of the run missing?", "Yes, the end") in [x[:2] for x in facts(r)["rows"]] and "breaks off without" in render_drove(r) and "FILE_NOT_FINALIZED" in [x["code"] for x in drove_json(r)["facts"]], render_drove(r))
    r, F = look(bag(p, out)); check("cut out, times left alone: missing, and nobody accused of moving times", "PIECE_CUT_OUT" not in F and "340 messages" in F["NUMBERS_MISSING"].message and F["NUMBERS_MISSING"].severity == "warn", F)
    r, F = look(bag(p, lambda topic, s: topic != "/joy" or not 20 <= s < 22)); check("only the joystick removed for two seconds: said, with its name", "40 messages of /joy are missing at 00:19.9" in F["NUMBERS_MISSING"].message and "Maybe" in str(facts(r)), F)
    r, F = look(bag(p, lambda topic, s: topic != "/joy" or not 20 <= s < 20.1)); check("two messages lost on the way: not worth a word", not F, F)
    r, F = look(bag(p, number=lambda topic, n: n if n % 1000 < 500 else n % 1000)); check("a sender that starts again: no accusation", "PIECE_CUT_OUT" not in F, F)
    r, F = look(bag(p, lambda topic, s: int(s * 20) % 3 == 0)); check("a bag thinned out: not judged", not F, F)
    r, F = look(bag(p, number=lambda topic, n: 0)); check("numbers that are never set: not judged", not F, F)
    r, F = look(bag(p, out, back, plain=True)); check("messages without a header: their first bytes aren't taken for numbers", not r.log.skips, r.log.skips)
    r, F = look(bag(p, out, back, number=lambda topic, n: n - {"/odom": 100, "/imu": 200, "/joy": 40}[topic] if n >= {"/odom": 1350, "/imu": 2700, "/joy": 540}[topic] else n)); check("known miss: the numbers corrected too", "PIECE_CUT_OUT" not in F, F)
# honest logs that once were called changed: an outage after which everything arrives at once, a sender that speeds up, one that takes over
from types import SimpleNamespace
from quaill.checks.stated import cut_out, skips, stamp_steps, taken_out
T = ("/odom", "/imu", "/joy")
hidden = lambda numbers: [g["hidden"] for g in skips(numbers) if g["hidden"]]
late = lambda hz: [(n, int(n / hz * NS) if n < 20 * hz or n > 26 * hz else 26 * NS + n) for n in range(60 * hz) if not 22 * hz < n < 25 * hz]
check("a network outage, then a burst: no accusation", not hidden({"/odom": late(50), "/imu": late(100), "/joy": late(20)}), skips({"/odom": late(50), "/imu": late(100), "/joy": late(20)}))
def wheel():
    v, t = [], 0
    for n in range(6000):
        t += NS // 200 if 40 * NS < t < 65 * NS else NS // 10 if t < 40 * NS else NS // 200
        if not 3000 <= n < 3040: v.append((n, t))
    return v
check("senders that speed up while they drive, a moment lost then: no accusation", not hidden({"/left": wheel(), "/right": wheel()}))
one = lambda a, b, first: [(k + first, k * NS // 50) for k in range(a * 50, b * 50)]
check("another sender takes over: no accusation", not hidden({f"{t}\0{c}": one(a, b, f) for t in T[:2] for c, a, b, f in ((1, 0, 30, 0), (2, 30, 60, 3000))}))

def steps(robot=lambda s: 0, recorder=lambda s: 0, keep=lambda s: True, topics=4):
    """a minute of messages with stamps; robot and recorder: what their clocks are off by at each second"""
    return stamp_steps({f"/t{j}": [(T0 + int((s + recorder(s)) * NS) + 2_000_000 + 300_000 * (k % 7), T0 + int((s + robot(s)) * NS)) for k in range(60 * (10 + 10 * j)) if keep(s := k / (10 + 10 * j))] for j in range(topics)})
cut = steps(recorder=lambda s: -2 * (s >= 22), keep=lambda s: not 20 <= s < 22)
check("ROS 2, two seconds cut out and the times moved back: how much and where", len(cut) == 1 and abs(cut[0]["size"] - 2 * NS) < NS // 10 and abs(cut[0]["at"] - T0 - 20 * NS) < NS and cut[0]["senders"] == 4, cut)
check("untouched: silent", not steps()); check("cut out, times left alone: silent here", not steps(keep=lambda s: not 20 <= s < 22))
check("the recorder's clock is set back, or forward: silent", not steps(recorder=lambda s: -2 * (s >= 30)) and not steps(recorder=lambda s: 2 * (s >= 30)))
check("the recorder falls behind and catches up: silent", not steps(recorder=lambda s: max(0, min(s - 30, 5 - (s - 30) * 9)) if 30 <= s < 33 else 0))
check("two topics of one camera prove too little", not steps(recorder=lambda s: -2 * (s >= 22), keep=lambda s: not 20 <= s < 22, topics=2))
import time; t0 = time.time(); n = 40_000; stamp_steps({"/two": sorted([(k * NS // 100, k * NS // 100) for k in range(1, n)] + [(k * NS // 100 + 1, k * NS // 100 - 6 * NS // 10) for k in range(100, n)])}); check("two senders on one topic, one late: no hours of sorting", time.time() - t0 < 15, time.time() - t0)

# which holes in the numbering are a smaller copy, and which are a piece taken out
L = lambda gone: SimpleNamespace(gone=gone, start=0, end=60 * NS)
joy = [(int(t * NS), int((t + .02) * NS), 1) for t in (20 + k / 20 for k in range(200))]
check("only the joystick, for ten seconds: taken out, not a smaller copy", len(cut_out(L(joy))) == 1 and "200 at 00:20, in 200 places within 10" in taken_out(L(joy)), taken_out(L(joy)))
thin = [(k * NS, k * NS + 1000, 1) for k in range(60)]
check("one topic left out everywhere: a smaller copy", not cut_out(L(thin)) and "smaller copy" in taken_out(L(thin)))
check("a large hole among small ones: named", [h[2] for h in cut_out(L(thin + [(20 * NS + 5, 20 * NS + 9, 320)]))] == [320])
from quaill.checks.stated import made_up
Q = lambda *m: SimpleNamespace(messages=[SimpleNamespace(topic=t, stamp=s, schema_name=k) for t, s, k in m])
two = lambda step, off=0: Q(*[(t, T0 + k * step + off, "sensor_msgs/msg/Imu") for t in ("/imu", "/odom") for k in range(80)])
check("times in whole milliseconds on every sender: probably simulated", "whole number of milliseconds" in (made_up(two(20_000_000)) or ""))
check("one time that isn't: nothing is said", made_up(two(20_000_000, 1000)) is None and made_up(Q(*[(m.topic, m.stamp, "a/B") for m in two(20_000_000).messages], ("/x", T0 + 5, "a/B"))) is None)
check("one sender alone, or no times: nothing is said", made_up(Q(*[("/imu", T0 + k * 20_000_000, "a/B") for k in range(80)])) is None and made_up(Q(*[("/imu", 0, None)] * 80)) is None)
check("a simulator's own messages are named", "gazebo_msgs/ModelStates" in (made_up(Q(("/g", 0, "gazebo_msgs/ModelStates"))) or "") and "what time it is" in (made_up(Q(("/clock", 0, "rosgraph_msgs/msg/Clock"))) or ""))
print("\nstated ok" if not bad else f"\n{bad} FAILED"); sys.exit(bool(bad))
