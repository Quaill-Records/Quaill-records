"""What can be changed in a sealed log without breaking a link: descriptions, a cut beginning, minutes after a restart,
the date, everything that isn't a message. Each must show, and honest logs of the same shape must not fail.

python tests/check_chain.py
"""
import contextlib
import copy
import io
import json
import pathlib
import random
import struct
import sys
import tempfile

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
from mcap.reader import make_reader
from mcap.writer import Writer

from quaill.chain import ChainBuilder
from quaill.engine import run
from quaill.findings import fmt_abs
from quaill.gen import DEMO_SIGNER, generate
from quaill.inputs import TYPE_DEFS
from quaill.mcapio import CHAIN_TOPIC, CONTROL_TOPIC, MSG_DEFS, SESSION_TOPIC, cdr_encoder, fields_of

NS = 10**9
bad = 0


def check(ok, what, r=None):
    global bad
    bad += not ok
    print(("ok: " if ok else "FAIL: ") + what)
    if not ok and r is not None:
        print("   ", r.grades(), [f"{f.severity} {f.code}" for f in r.findings if f.severity != "info"])


def load(p):
    with open(p, "rb") as f:
        return [dict(t=m.log_time, topic=c.topic, enc=c.message_encoding, sn=s.name, se=s.encoding, sd=bytes(s.data), data=bytes(m.data)) for s, c, m in make_reader(f).iter_messages()]


def save(p, ms, attach=(), **kw):
    with open(p, "wb") as f:
        w = Writer(f, **kw)
        w.start(profile="ros2", library="test")
        schemas, chans = {}, {}
        for m in sorted(ms, key=lambda m: m["t"]):
            sk = (m["sn"], m["se"], m["sd"])
            ck = (m["topic"], m["enc"], sk)
            if sk not in schemas:
                schemas[sk] = w.register_schema(name=sk[0], encoding=sk[1], data=sk[2])
            if ck not in chans:
                chans[ck] = w.register_channel(topic=m["topic"], message_encoding=m["enc"], schema_id=schemas[sk])
            w.add_message(channel_id=chans[ck], log_time=m["t"], publish_time=m["t"], sequence=0, data=m["data"])
        for name in attach:
            w.add_attachment(create_time=0, log_time=0, name=name, media_type="video/mp4", data=b"x")
        w.finish()
    return str(p)


def look(p, witness, key):
    with contextlib.redirect_stdout(io.StringIO()):
        return run(str(p), "quaill-control", str(witness), 2.0, str(key))


def codes(r, severity):
    return {f.code for f in r.findings if f.severity == severity}


def who(r):
    return [s.who for s in r.control.segments]


def seal(ms, restart=None, recv=lambda t: t, stamp=lambda t: t, head_every=10, skip_first=0):
    """What the ROS 2 recorder would have written over the same messages. restart: (down, up) in seconds; a restarted
    recorder doesn't seal its own first two markers. skip_first: links of the second session that the bag missed."""
    ms = [m for m in ms if m["topic"] != CHAIN_TOPIC]
    t0, enc, rng = ms[0]["t"], cdr_encoder(*MSG_DEFS[CHAIN_TOPIC]), random.Random(3)
    out, heads, one, two, due = [], [], ChainBuilder("rec-0001", DEMO_SIGNER), ChainBuilder("rec-0002", DEMO_SIGNER), 0
    for m in copy.deepcopy(ms):
        at = (m["t"] - t0) / NS
        if m["topic"] == "/cmd_vel":  # real commands hardly ever repeat to the last digit
            m["data"] = m["data"][:-8] + struct.pack("<d", struct.unpack("<d", m["data"][-8:])[0] + rng.uniform(-1e-5, 1e-5))
        cb = one if restart is None or at < restart[0] else two
        t, m["t"] = m["t"], stamp(m["t"])
        out.append(m)
        if restart and (restart[0] <= at < restart[1] or (abs(at - restart[1]) < 1e-6 and m["topic"] == SESSION_TOPIC)):
            continue
        link = cb.add(m["topic"], m["data"], recv(t))
        if cb is one or link["seq"] > skip_first:
            out.append(dict(t=m["t"], topic=CHAIN_TOPIC, enc="cdr", sn=MSG_DEFS[CHAIN_TOPIC][0], se="ros2msg", sd=MSG_DEFS[CHAIN_TOPIC][1].encode(), data=enc(link)))
        if at >= due or m is ms[-1]:
            heads.append({k: link[k] for k in ("session_id", "seq", "link", "recv_time", "key_id")})
            due = at + head_every
    heads.append({k: link[k] for k in ("session_id", "seq", "link", "recv_time", "key_id")})
    return out, {"entries": heads}


with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as d:
    d = pathlib.Path(d)
    g = generate(str(d / "clean.mcap"), "delivery", encoding="cdr")
    wit, key = g["witness"], g["pubkey"]
    clean = load(g["path"])
    t0 = clean[0]["t"]
    at = lambda m: (m["t"] - t0) / NS

    r = look(g["path"], wit, key)
    check(r.exit_code == 0 and r.grades()["L1 integrity"] == "PASS" and "human" in who(r), "untouched log: L1 PASS, human seen", r)

    # ---- descriptions
    def describe(fn, src=None):
        o = copy.deepcopy(src or clean)
        for m in o:
            fn(m)
        return o

    def mode(m):
        if m["topic"] == CONTROL_TOPIC:
            m["sd"] = m["sd"].replace(b"uint8 mode\n", b"bool mode\n").replace(b"operator_ref", b"text1")

    def teleop(name, text, topic="/teleop/cmd_vel"):
        def fn(m):
            if m["topic"] == topic:
                m["sn"], m["sd"] = name, text
        return fn

    r = look(save(d / "a.mcap", describe(lambda m: (mode(m), teleop("std_msgs/msg/String", b"float64[6] data\n")(m)))), wit, key)
    check("DESCRIPTION_CHANGED" in codes(r, "fail") and r.grades()["L1 integrity"] == "FAIL" and "human" in who(r), "'uint8 mode' made 'bool mode': fails, and the human is still seen", r)

    def named(m):
        if m["topic"] == CONTROL_TOPIC:
            m["sn"] = "std_msgs/msg/UInt8"
    r = look(save(d / "a.mcap", describe(named)), wit, key)
    check("DESCRIPTION_CHANGED" in codes(r, "fail") and "human" in who(r), "control reports under another type's name: fails, human still seen", r)

    def encoded(m):
        if m["topic"] == CONTROL_TOPIC and 60 <= at(m) < 90:
            m["enc"], m["se"] = "json", "jsonschema"
    r = look(save(d / "a.mcap", describe(encoded)), wit, key)
    check("DESCRIPTION_CHANGED" in codes(r, "fail") and "human" in who(r), "the human's reports called JSON: fails, human still seen", r)

    def commented(m):  # rosbag2 copies the .msg file as it is, comments and constants included
        if m["topic"] == CONTROL_TOPIC:
            m["sd"] = b"# who drives\n\nuint8 NO_COMMAND=0\nuint8 MANUAL=4\n" + m["sd"].replace(b"uint8 mode\n", b"uint8   mode      # one of the constants\n").replace(b"builtin_interfaces/Time stamp", b"builtin_interfaces/msg/Time stamp")
    r = look(save(d / "a.mcap", describe(commented)), wit, key)
    check(r.exit_code == 0 and "DESCRIPTION_CHANGED" not in codes(r, "fail"), "comments and constants, as the real recorder writes them: no finding", r)

    def newer(m):
        if m["topic"] == CONTROL_TOPIC:
            m["sd"] = m["sd"].replace(b"string reason\n", b"string reason\nstring added_later\n")
    r = look(save(d / "a.mcap", describe(newer)), wit, key)
    check(r.exit_code == 0 and "human" in who(r), "a later version with one more field at the end: still read, no finding", r)

    h = generate(str(d / "hidden.mcap"), "delivery", "hidden-teleop", encoding="cdr")
    hidden = load(h["path"])
    for name, text in (("std_msgs/msg/String", b"string data\n"), ("sensor_msgs/msg/Temperature", b"float64[6] data\n"), ("acme_msgs/msg/Status", b"float64[6] data\n"), ("geometry_msgs/msg/Twist", b"float64[3] linear\nfloat64[3] angular\n")):
        r = look(save(d / "a.mcap", describe(teleop(name, text), hidden)), h["witness"], h["pubkey"])
        check("CONTROL_INCONSISTENT" in codes(r, "fail") and "DESCRIPTION_CHANGED" in codes(r, "fail") | codes(r, "warn"), f"hidden human, commands called {name}: still found, and the name is doubted", r)

    # ---- the beginning
    late = [m for m in clean if at(m) >= 100 or m["topic"] == SESSION_TOPIC]
    for m in late:
        m = m if at(m) >= 100 else m.update(t=t0 + 100 * NS)
    r = look(save(d / "a.mcap", late), wit, key)
    check(r.exit_code == 0 and r.grades()["L1 integrity"] == "PARTIAL", "the first 100 s are not in the file: L1 PARTIAL, not PASS", r)
    clean = load(g["path"])
    r = look(save(d / "a.mcap", [m for m in clean if at(m) >= 100 or m["topic"] in (SESSION_TOPIC, CHAIN_TOPIC)]), wit, key)
    check(r.exit_code == 1 or r.grades()["L1 integrity"] == "PARTIAL", "the same with the links kept: not PASS", r)
    r = look(save(d / "a.mcap", [m for m in clean if at(m) >= 4 or m["topic"] == SESSION_TOPIC]), wit, key)
    check(r.exit_code == 0 and r.grades()["L1 integrity"] == "PASS" and "CHAIN_STARTS_LATE" in codes(r, "warn"), "bag started 4 s after the recorder, as `ros2 bag record` does: PASS, with the warning", r)

    # ---- after a restart
    w2 = d / "w.json"

    def sealed(name, keep=lambda m: True, **kw):
        ms, w = seal(clean, **kw)
        w2.write_text(json.dumps(w))
        return look(save(d / name, [m for m in ms if keep(m)]), w2, key)

    r = sealed("a.mcap", restart=(200, 210))
    check(r.exit_code == 0 and r.grades()["L1 integrity"] == "PASS" and "CHAIN_RESTART" in codes(r, "info"), "honest restart of the recorder: PASS", r)
    r = sealed("a.mcap", restart=(200, 210), skip_first=30)
    check(r.exit_code == 0, "honest restart, the bag missed the first 30 links of the new session: no failure", r)

    def moved(m):  # everything but the links goes, and the restart's two markers are put at the end of the hole
        if m["topic"] == CHAIN_TOPIC or not 200 <= at(m) < 400:
            return True
        if m["topic"] == SESSION_TOPIC:
            m["t"] = t0 + 400 * NS - 1
            return True
        return False
    r = sealed("a.mcap", keep=moved, restart=(200, 210))
    check("MESSAGE_MISSING" in codes(r, "fail"), "3:20 to 6:40 deleted after a restart, links kept: fails", r)

    def moved_with_links(m):
        return moved(m) and not (m["topic"] == CHAIN_TOPIC and 200 <= at(m) < 400)
    r = sealed("a.mcap", keep=moved_with_links, restart=(200, 210))
    check("CHAIN_BROKEN" in codes(r, "fail"), "the same, with the links deleted too: fails", r)

    def few(m):
        return not (210 <= at(m) < 218 and m["topic"] != SESSION_TOPIC)
    r = sealed("a.mcap", keep=few, restart=(209.5, 210))
    check("MESSAGE_MISSING" in codes(r, "fail"), "only the first 8 s after a restart deleted, links and all: fails", r)

    # ---- the ways ROS allows to write the same type
    whole = TYPE_DEFS["trajectory_msgs/msg/JointTrajectory"]
    short = whole.replace("trajectory_msgs/JointTrajectoryPoint[]", "JointTrajectoryPoint[]").replace("trajectory_msgs/msg/JointTrajectoryPoint[]", "JointTrajectoryPoint[]")
    check(short != whole and fields_of(whole, short.encode()), "a field's type without its package, as ROS writes it: the same description")
    check(not fields_of(whole, short.replace("float64[] velocities", "float32[] velocities").encode()), "an inner type with other fields: not the same")

    # ---- times
    check(fmt_abs(2**70).endswith("s after 1970"), "a forged link's absurd time: no crash when it is printed")
    r = look(save(d / "a.mcap", describe(lambda m: m.update(t=m["t"] - 86400 * NS))), wit, key)
    said = next((f.message for f in r.findings if f.code == "TIMES_SHIFTED"), "")
    check(r.grades()["L1 integrity"] == "PARTIAL" and "1440 min" in said and "2026-10-23" not in said.split("signed ones, which")[0], "the whole log moved to the day before: PARTIAL, and the signed times are given", r)
    step = lambda t: t + 60 * NS if t - t0 >= 100 * NS else t
    r = sealed("a.mcap", recv=step, stamp=step)
    check(any(f.code == "GAP_UNEXPLAINED" and "clock was set forward" in f.message for f in r.findings), "honest clock set forward by 60 s: the finding names that cause", r)

    # ---- the witness
    ms, w = seal(clean)
    w2.write_text(json.dumps({"entries": w["entries"][2:3]}))
    r = look(save(d / "a.mcap", ms), w2, key)
    check(r.grades()["L1 integrity"] == "PARTIAL" and "UNWITNESSED_TAIL" in codes(r, "warn"), "one witness head at 0:20 for ten minutes: PARTIAL", r)
    w2.write_text(json.dumps({"entries": [e for e in w["entries"] if e["recv_time"] < t0 + 575 * NS]}))
    r = look(str(d / "a.mcap"), w2, key)
    check(r.grades()["L1 integrity"] == "PASS", "the last 25 s without a head: still PASS", r)

    # ---- added to a sealed log
    def program(t, *names):
        b = json.dumps({"every_s": 5, "topics": {"/cmd_vel": {"from": names}}}).encode() + b"\0"
        return dict(t=t0 + int(t * NS), topic="/quaill/sources", enc="cdr", sn="std_msgs/msg/String", se="ros2msg", sd=b"string data\n", data=b"\0\1\0\0" + struct.pack("<I", len(b)) + b)
    half = [m for m in clean if at(m) < 90]
    ms, w = seal(sorted(half + [program(t + 0.3, "/planner") for t in range(0, 90, 5)], key=lambda m: m["t"]))
    w2.write_text(json.dumps(w))
    r = look(save(d / "a.mcap", ms), w2, key)
    check("MESSAGE_UNCHAINED" not in codes(r, "fail") and [p.name for p in r.sources.programs] == ["/planner"], "sealed lists of connected programs: used, no finding", r)
    r = look(save(d / "a.mcap", ms + [program(t + 0.4, "/planner", "/joy_teleop") for t in range(40, 60, 5)]), w2, key)
    check("MESSAGE_UNCHAINED" in codes(r, "fail") and [p.name for p in r.sources.programs] == ["/planner"], "lists that name one more program, added later: fails, and they aren't used", r)
    hole = [m for m in clean if not 40 <= at(m) < 44]
    ms, w = seal(hole)
    w2.write_text(json.dumps(w))
    fill = [dict(m, t=m["t"] + 20 * NS) for m in clean if 20 <= at(m) < 24 and not m["topic"].startswith("/quaill/")]
    r = look(save(d / "a.mcap", ms + fill), w2, key)
    check("GAP_UNSEALED" in codes(r, "warn") and r.grades()["L2 completeness"] == "PARTIAL", "four seconds that weren't recorded, filled with copies of other messages: not PASS", r)
    ms, w = seal(clean)
    w2.write_text(json.dumps(w))
    r = look(save(d / "a.mcap", ms + [dict(m, topic="/camera/info") for m in fill]), w2, key)
    check("GAP_UNSEALED" not in codes(r, "warn") and r.grades()["L2 completeness"] == "PASS", "a topic that nobody seals, beside sealed ones: no gap is claimed", r)

    # ---- beside the messages
    r = look(save(d / "a.mcap", clean, attach=["front.mp4"]), wit, key)
    check(r.exit_code == 0 and any(f.code == "NOT_IN_CHAIN" and "front.mp4" in f.message for f in r.findings), "an attached video: named as not sealed", r)
    p = save(d / "a.mcap", clean, chunk_size=1 << 16)
    raw = bytearray(pathlib.Path(p).read_bytes())
    with open(p, "rb") as f:
        ix = make_reader(f).get_summary().chunk_indexes
    k = raw.rfind(struct.pack("<QQQQ", ix[3].message_start_time, ix[3].message_end_time, ix[3].chunk_start_offset, ix[3].chunk_length)) - 9
    raw[k] = 0x80  # a kind of record that readers must skip: the fourth chunk is no longer in the index
    pathlib.Path(p).write_bytes(raw)
    r = look(p, wit, key)
    check(any(f.code == "FILE_PARTIAL_READ" and "index leaves out" in f.message for f in r.findings) and len(r.log.messages) == len(clean), "a chunk taken out of the index: said, and its messages are read", r)

print("ok: chain" if not bad else f"{bad} FAILED")
sys.exit(bool(bad))
