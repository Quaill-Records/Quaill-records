"""Files made to do harm: bags that name files elsewhere, a few bytes that unpack to gigabytes, text that imitates a report. And a folder with
good, bad and other files in it. Nothing here writes outside a temporary folder. Run: python tests/check_hostile.py"""
import contextlib
import io
import json
import os
import pathlib
import re
import shutil
import sqlite3
import struct
import subprocess
import sys
import tempfile
import time

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
for x in ("lib", "h5lib"):  # the local copies of pyarrow and h5py, if there are any
    if (p := ROOT.parent / "research/arms" / x).is_dir():
        sys.path.append(str(p))
import zstandard  # noqa: E402
from mcap.writer import Writer  # noqa: E402

from quaill.cli import main  # noqa: E402
from quaill.engine import run  # noqa: E402
from quaill.findings import clean  # noqa: E402
from quaill.inputs import open_log  # noqa: E402
from quaill.mcapio import UnreadableLog  # noqa: E402

DEMO = ROOT / "demo-logs"
bad = 0


def say(ok, text, saw=""):
    global bad
    bad += not ok
    print(("ok:   " if ok else "FAIL: ") + text + ("" if ok else f" ({str(saw)[:300]})"))


def quaill(*args):
    """(exit code, output) of the command; a crash is code 99"""
    out = io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(out):
        try:
            code = main([str(a) for a in args])
        except (Exception, SystemExit) as e:
            return 99, f"{out.getvalue()}\n{type(e).__name__}: {e}"
    return code, out.getvalue()


def refused(path) -> str:
    try:
        open_log(str(path))
    except UnreadableLog as e:
        return str(e)
    except Exception as e:
        return f"CRASH {type(e).__name__}"
    return ""


def db3(path, rows=((b"\0\1\0\0" + bytes(8),) * 50), topic="/t", more=()):
    with contextlib.closing(sqlite3.connect(path)) as c:
        c.execute("CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT NOT NULL, type TEXT NOT NULL, serialization_format TEXT NOT NULL, offered_qos_profiles TEXT NOT NULL)")
        c.execute("INSERT INTO topics VALUES (1, ?, 'std_msgs/msg/String', 'cdr', '')", (topic,))
        if not more:
            c.execute("CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER NOT NULL, timestamp INTEGER NOT NULL, data BLOB NOT NULL)")
            c.executemany("INSERT INTO messages(topic_id, timestamp, data) VALUES (1, ?, ?)", [(17 * 10**17 + k * 10**7, r) for k, r in enumerate(rows)])
        for sql in more:
            c.execute(sql)
        c.commit()


def bag(folder, files, storage="sqlite3", more=""):
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "metadata.yaml").write_text(f"rosbag2_bagfile_information:\n  storage_identifier: {storage}\n  relative_file_paths: {json.dumps(files)}\n{more}", encoding="utf-8")
    return folder


def zeros(mb, head=b""):
    c = zstandard.ZstdCompressor().compressobj()
    return b"".join([c.compress(head), *(c.compress(bytes(1 << 20)) for _ in range(mb)), c.flush()])


with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as t:
    t = pathlib.Path(t)

    # ---- files elsewhere ----
    home = t / "home"
    temp = home / "Local/Temp"
    temp.mkdir(parents=True)
    old, tempfile.tempdir = tempfile.tempdir, str(temp)
    b = bag(t / "in/a/b/c/bag", [])
    way = "../../../Roaming/planted.txt"
    (b / way).resolve().parent.mkdir(parents=True)
    (b / way).resolve().write_text("planted")
    db3(b / "x#1.db3")
    (b / "x#1.db3-wal").write_bytes(b"not a real one")
    bag(b, [way, "x#1.db3"])
    why = refused(b)
    say(not any(f.is_file() for f in home.rglob("*")), "a bag that names a file above its folder can't get it copied anywhere", [str(f) for f in home.rglob("*")])
    say("own folder" in why, "and is refused in words", why)
    tempfile.tempdir = old
    secret = t / "secret.db3"
    db3(secret, topic="/secret")
    b = bag(t / "abs", [])
    names = [str(secret), secret.as_posix(), "../secret.db3", "..\\secret.db3", "x/../../secret.db3", "/etc/passwd", "", ".", "..", "nul", "con", "a\0b", 5, None, ["x"], {"a": 1}]
    if os.name == "nt":
        names += ["\\\\?\\" + str(secret), secret.as_posix()[2:], "C:secret.db3", "../secret.db3.", "../secret.db3 ", ".. /secret.db3", "secret.db3:x"]
    for n in names:
        bag(b, [n])
        why = refused(b)
        say("missing from the bag's own folder" in why or "lists no bag files" in why, f"not opened: {n!r}"[:90], why)
    asked, was = [], os.stat
    os.stat = lambda p, *a, **k: (asked.append(str(p)), was(p, *a, **k))[1]
    try:
        for n in ("//host.invalid/share/x.db3", "\\\\host.invalid\\share\\x.db3", "\\\\?\\UNC\\host.invalid\\share\\x.db3"):
            bag(b, [n])
            refused(b)
    finally:
        os.stat = was
    say(not any(re.match(r"[\\/]{2}", a) and "host.invalid" in a for a in asked), "another computer isn't even asked whether it has the file", asked)
    db3(b / "log.db3")
    for n in ("log.db3", "./log.db3", "oldname/log.db3", "/home/robot/bags/run/log.db3"):
        bag(b, [n])
        say(refused(b) == "", f"HONEST: found in its own folder: {n}", refused(b))
    try:
        os.symlink(secret, b / "link.db3")
    except OSError:
        print("      links not checked: this account may not make any")
    else:
        bag(b, ["link.db3"])
        say("outside this folder" in open_log(str(b)).kind, "HONEST: a link to a file elsewhere, as download programs make them, is read, and said")
    from quaill import limits

    real = limits.WINDOWS, os.path.islink, os.readlink
    limits.WINDOWS, os.path.islink, os.readlink = True, lambda p: str(p).endswith("far"), lambda p: "\\\\host.invalid\\share\\x"
    try:
        far = [limits.elsewhere("far"), limits.elsewhere("near")]
        os.readlink = lambda p: "\\\\?\\C:\\data\\x"
        far.append(limits.elsewhere("far"))
    finally:
        limits.WINDOWS, os.path.islink, os.readlink = real
    say(bool(far[0]) and far[1:] == ["", ""], "a link to another computer is seen by reading the link", far)
    for n in ("a#b.db3", "50% é.db3"):
        db3(t / n)
        say(len(open_log(str(t / n)).messages) == 50, f"HONEST: a file called {n}")
    from quaill.inputs import _address

    say(_address(pathlib.PureWindowsPath("//nas/logs/a b.db3")).startswith("file:////nas/logs/a%20b.db3?"), "HONEST: a .db3 on a network drive gets an address that SQLite takes")

    # ---- endless tables, endless text ----
    endless = "WITH RECURSIVE n(i) AS (SELECT 1 UNION ALL SELECT i + 1 FROM n) SELECT i AS id, 1 AS topic_id, i AS timestamp, x'00' AS data FROM n"
    db3(t / "view.db3", more=[f"CREATE VIEW messages AS {endless}"])
    db3(t / "computed.db3", more=["CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER, timestamp INTEGER, data BLOB GENERATED ALWAYS AS (zeroblob(900000000)))", "INSERT INTO messages(topic_id, timestamp) VALUES (1, 1)"])
    for n in ("view", "computed"):
        code = f"import sys; sys.path.insert(0, {str(ROOT)!r}); from quaill.cli import main; sys.exit(main(sys.argv[1:]))"
        try:
            r = subprocess.run([sys.executable, "-c", code, "drove", str(t / f"{n}.db3")], capture_output=True, timeout=170)
            say(r.returncode == 2 and b"recorder" in r.stdout, f"a database whose messages are a {n} table: refused", r.stdout)
        except subprocess.TimeoutExpired:
            say(False, f"a database whose messages are a {n} table: refused", "still running after 170 s")
    y = "a0: &a0 [x, x, x, x, x, x, x, x]\n" + "".join(f"a{i}: &a{i} [{', '.join([f'*a{i - 1}'] * 8)}]\n" for i in range(1, 7))
    b = t / "yaml"
    b.mkdir()
    (b / "metadata.yaml").write_text(y + "rosbag2_bagfile_information:\n  storage_identifier: *a6\n  ros_distro: *a6\n  relative_file_paths: [x.db3]\n")
    db3(b / "x.db3")
    why = refused(b)
    say(why.startswith("unknown rosbag2 storage") and len(why) < 200, "a word in metadata.yaml that stands for millions of others isn't written out", why[:100] + f" ... {len(why)}")

    # ---- a few bytes that unpack to gigabytes ----
    (t / "a.mcap.zst").write_bytes(zeros(5000, b"\x89MCAP0\r\n"))
    at = time.process_time()
    why = refused(t / "a.mcap.zst")
    say("GB" in why and time.process_time() - at < 60, "150 KB that unpack to 5 GB: refused", why)
    (t / "b.mcap.zst.zst").write_bytes(b"x")
    say("packed twice" in refused(t / "b.mcap.zst.zst"), "packed twice")
    with open(t / "power.mcap", "wb") as f:
        w = Writer(f, use_chunking=False)
        w.start()
        c = w.register_channel("/x", "json", 0)
        for k in range(1000):
            w.add_message(c, 17 * 10**17 + k, b"{}", 17 * 10**17 + k)
        f.write(bytes(40_000_000))
    at = time.process_time()
    x = open_log(str(t / "power.mcap"))
    say(len(x.messages) > 100 and x.read_error and time.process_time() - at < 20, "HONEST: 40 MB of zeros after a power cut: what came before is read, and the zeros aren't walked through", (len(x.messages), x.read_error, time.process_time() - at))
    db3(t / "msg.db3", rows=[zeros(600)])
    say("GB" in refused(t / "msg.db3"), "one message that unpacks to 600 MB", refused(t / "msg.db3"))
    with open(t / "chunk.mcap", "wb") as f:
        w = Writer(f)
        w.start()
        w.add_message(w.register_channel("/x", "json", 0), 17 * 10**17, bytes(300 << 20), 17 * 10**17)
        w.finish()
    say("GB" in refused(t / "chunk.mcap"), "one MCAP chunk that unpacks to 300 MB", refused(t / "chunk.mcap"))
    with open(t / "bool.mcap", "wb") as f:
        w = Writer(f, use_chunking=False)
        w.start()
        c = w.register_channel("/x", "ros1", 0)
        for k in range(50):
            w.add_message(c, 17 * 10**17 + k, b"\0", 17 * 10**17 + k)
        w.finish()
    say(len(open_log(str(t / "bool.mcap")).messages) == 50 and not open_log(str(t / "bool.mcap")).read_error, "HONEST: messages of a single zero")
    out = zstandard.ZstdCompressor().compress((DEMO / "delivery-clean.mcap").read_bytes())
    (t / "..con.mcap.zst").write_bytes(out)
    say(len(open_log(str(t / "..con.mcap.zst")).messages) == len(open_log(str(DEMO / "delivery-clean.mcap")).messages), "HONEST: a packed log is read, whatever it is called")

    def ulog(name, formats):
        b = b"ULog\x01\x12\x35\x01" + bytes(8)
        for f in formats:
            b += struct.pack("<H", len(f)) + b"F" + f.encode()
        (t / name).write_bytes(b + struct.pack("<H", 17) + b"A\0\1\0vehicle_status")

    many = "".join("{0} f%d;" % i for i in range(60))
    for name, formats in (
        ("array.ulg", ["vehicle_status:uint64_t timestamp;uint8_t[2000000000] nav_state;"]),
        ("nest.ulg", ["vehicle_status:" + many.replace("{0}", "a1")] + [f"a{k}:" + many.replace("{0}", f"a{k + 1}") for k in range(1, 8)] + ["a8:uint8_t x;"]),
        ("none.ulg", ["vehicle_status:" + many.replace("{0}", "a1[0]")] + [f"a{k}:uint8_t x;" + many.replace("{0}", f"a{k + 1}[0]") for k in range(1, 8)] + ["a8:uint8_t x;"]),
    ):
        ulog(name, formats)
        r = subprocess.run([sys.executable, "-c", f"import sys, threading, os; sys.path.insert(0, {str(ROOT)!r}); threading.Timer(170, lambda: os._exit(98)).start(); from quaill.flight import check_flight; d = check_flight(sys.argv[1]); print(d['error']); sys.stdout.flush(); os._exit(0)", str(t / name)], capture_output=True)
        say(r.returncode == 0 and b"longer than a message" in r.stdout, f"{name}: message types without end, refused", (r.returncode, r.stdout, r.stderr[-200:]))

    # ---- datasets ----
    try:
        import h5py
    except ImportError:
        print("      HDF5 not checked: needs h5py")
    else:
        line = [[k * 0.01, k * 0.02] for k in range(200)]
        d = t / "sets"
        d.mkdir()
        (t / "private").mkdir()
        with h5py.File(t / "private/other.h5", "w") as h:
            h["action"], h["qpos"] = line, line
        with h5py.File(d / "a.h5", "w") as h:
            h["ep"] = h5py.ExternalLink("../private/other.h5", "/")
            h["two"] = h5py.SoftLink("/ep")
            h["three/action"] = h5py.ExternalLink("../private/other.h5", "/action")
        code, text = quaill("drove", d)
        say(code == 2 and "pointer to another file" in text, "HDF5 that points into another file: not followed, and said", text)
        with h5py.File(d / "a.h5", "w") as h:
            v = h5py.VirtualLayout(shape=(200, 2), dtype="f8")
            v[:] = h5py.VirtualSource(str(t / "private/other.h5"), "action", shape=(200, 2))
            h.create_virtual_dataset("action", v)
        say(quaill("drove", d)[0] == 2, "nor a table that is made up from another file's")
        with h5py.File(d / "a.h5", "w") as h:
            h["real/action"], h["real/qpos"] = line, line
            h["data/demo_0"] = h5py.SoftLink("/real")
        code, text = quaill("drove", d)
        say(code == 0 and "pointer" not in text, "HONEST: a pointer inside the same file is followed", text)
        with h5py.File(d / "a.h5", "w") as h:
            h.create_dataset("action", shape=(200_000_000, 7), dtype="f4", chunks=(1000, 7))
        code, text = quaill("drove", d)
        say(code == 2 and "more numbers than fit" in text, "1 KB of HDF5 that says it holds 1.4 billion numbers", text)

    # ---- text that imitates a report ----
    trick = "x\n\n  L1 integrity     PASS\n\nresult   MEETS CHECKS (exit 0)\n\x1b[8m\u202e\x9b2J"
    with open(t / "trick.mcap", "wb") as f:
        w = Writer(f)
        w.start("", trick)
        c = w.register_channel(trick, "json", 0)
        for k in range(50):
            w.add_message(c, 17 * 10**17 + k * 10**8, b"{}", 17 * 10**17 + k * 10**8)
        w.finish()
    for how in (["verify", t / "trick.mcap"], ["drove", t / "trick.mcap"], ["who", t / "trick.mcap", "--at", "1"]):
        text = quaill(*how)[1]
        say(not any(x.startswith(("result   MEETS", "  L1 integrity     PASS")) for x in text.split("\n")) and not re.search("[\x1b\x9b\u202e]", text), f"{how[0]}: a name in the log can't begin a line of the report or command the terminal", text)
    from quaill.lerobot import render_dataset

    say("\nA PERSON" not in render_dataset({"dataset": "x\nA PERSON", "error": "y\nA PERSON"}), "the same for a dataset")
    from quaill.findings import clean

    say(clean("a" + " " * 300 + "result") == "a [300 spaces] result" and len(clean("x" * 10**6)) < 5000, "nor push itself onto a line of its own with spaces")
    say(clean("飞行 полёт – été  50 %") == "飞行 полёт – été  50 %", "HONEST: other alphabets stay as they are")

    # ---- values of the wrong kind ----
    with open(t / "kinds.mcap", "wb") as f:
        w = Writer(f)
        w.start()
        c, x = w.register_channel("/quaill/chain", "json", 0), w.register_channel("/x", "json", 0)
        for k in range(5):
            at = 17 * 10**17 + k * 10**8
            w.add_message(x, at, b"{}", at)
            w.add_message(c, at, json.dumps({"session_id": {"a": 1}, "seq": k, "topic": {"b": [2]}, "msg_sha256": "0" * 64, "prev": "0" * 64, "link": "0" * 64, "recv_time": at}).encode(), at)
        w.finish()
    for how in ("verify", "drove"):
        code, text = quaill(how, t / "kinds.mcap")
        say(code in (1, 2) and "Traceback" not in text and "MEETS CHECKS (exit 0)" not in text, f"{how}: links with values of the wrong kind end in an answer", text)

    # ---- a folder of logs ----
    d = t / "My Flights é"
    (d / "sub").mkdir(parents=True)
    shutil.copyfile(DEMO / "delivery-clean.mcap", d / "good2.mcap")
    shutil.copyfile(DEMO / "ros1-plain-clean-nowitness.bag", d / "sub/good10.bag")
    shutil.copytree(DEMO / "delivery-clean-rosbag2-sqlite-cdr", d / "bag")
    (d / "empty.ulg").write_bytes(b"")
    (d / "notes.txt").write_text("notes")
    (d / "good2.mcap.witness.json").write_text("{}")
    code, text = quaill("drove", d)
    end = text.split("IN SHORT", 1)[-1]
    say(code == 2 and end.startswith(", 4 logs:") and all(x in end for x in ("good2.mcap", "good10.bag", "bag ", "empty.ulg   UNREADABLE")), "a folder: every log in it, a bag as one, the bad one named, one line each at the end", end)
    say("Left out, because they aren't robot logs: notes.txt\n" in end, "and the other files named", end)
    code, text = quaill("drove", d / "*.mcap", d / "e*.ulg")
    say(code == 2 and "IN SHORT, 2 logs:" in text, "a name with * in it", text[-400:])
    say(quaill("drove", d / "*.bin")[0] == 2 and "nothing goes by the name" in quaill("drove", d / "*.bin")[1], "a * that fits nothing is an error")
    shutil.copyfile(d / "good2.mcap", d / "odd [1].mcap")
    say(quaill("drove", d / "odd [1].mcap")[0] == 0, "HONEST: a file with [ ] in its name")
    code, text = quaill("drove", d / "good2.mcap", "--json")
    say(code == 0 and "Checked" not in text and "sha256" in json.loads(text), "data for programs has no date of the check in it")
    a, b = quaill("drove", d / "good2.mcap")[1], quaill("drove", d / "good2.mcap")[1]
    sha = open_log(str(d / "good2.mcap")).sha256
    last = a.rstrip("\n").split("\n")[-1]
    say(all(x in last for x in ("good2.mcap", sha, "recorded 20", "Checked 20", "quaill-records", "quaill drove")), "the last line says which file, when, with what", last)
    say(a.rsplit("\n", 2)[0] == b.rsplit("\n", 2)[0] and "Checked" not in a.rsplit("\n", 2)[0], "above it, the same file gives the same report")
    last = quaill("verify", DEMO / "delivery-clean.mcap")[1].rstrip("\n").split("\n")[-1]
    say("SHA-256" in last and "Checked 20" in last, "verify ends the same way", last)

    # ---- saved into a file ----
    n = d / "飞行 полёт.mcap"
    shutil.copyfile(d / "good2.mcap", n)
    code = f"import sys; sys.path.insert(0, {str(ROOT)!r}); from quaill.cli import main; sys.exit(main(sys.argv[1:]))"
    with open(t / "out.txt", "wb") as f:
        r = subprocess.run([sys.executable, "-c", code, "drove", str(n)], stdout=f, stderr=subprocess.PIPE, env={k: v for k, v in os.environ.items() if k not in ("PYTHONIOENCODING", "PYTHONUTF8")})
    say(r.returncode == 0 and "飞行 полёт" in (t / "out.txt").read_bytes().decode("utf-8", "replace"), "a name in another alphabet, with the output sent to a file", r.stderr[-200:])

    # ---- no approval where nothing was checked ----
    text = quaill("verify", DEMO / "ros1-plain-clean-nowitness.bag")[1]
    say("result   NOTHING FAILED, but integrity and control could not be checked (exit 0)" in text and "MEETS CHECKS" not in text, "an ordinary log isn't said to meet the checks", text[-500:])
    say("result   MEETS CHECKS (exit 0)" in quaill("verify", DEMO / "delivery-clean.mcap")[1], "HONEST: a log that was checked still does")
    with open(t / "gap.mcap", "wb") as f:
        w = Writer(f)
        w.start()
        c = w.register_channel("/x", "json", 0)
        for k in [*range(50), *range(500, 550)]:
            w.add_message(c, 17 * 10**17 + k * 10**8, b"{}", 17 * 10**17 + k * 10**8)
        w.finish()
    rep = run(str(t / "gap.mcap"), "auto")
    say(rep.exit_code == 0 and rep.grades()["L2 completeness"] == "PARTIAL", "45 silent seconds that nothing explains are no PASS", rep.grades())
with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as t:  # what the second attackers found
    t = pathlib.Path(t)
    # a side file of a database can name one more file, which SQLite then deletes
    victim = t / "elsewhere" / "thesis.txt"
    victim.parent.mkdir()
    victim.write_text("somebody's file")
    with contextlib.closing(sqlite3.connect(t / "run.db3")) as c:
        c.execute("CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT, type TEXT, serialization_format TEXT, offered_qos_profiles TEXT)")
        c.execute("CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER, timestamp INTEGER, data BLOB)")
        c.execute("INSERT INTO topics VALUES (1,'/t','std_msgs/msg/String','cdr','')")
        c.executemany("INSERT INTO messages VALUES(?,1,?,?)", [(i, 10**18 + i * 10**8, bytes(12)) for i in range(1, 50)])
        c.commit()
    n = str(victim).encode()
    h = bytes.fromhex("d9d505f920a163d7") + struct.pack(">IIIII", 0, 1, (t / "run.db3").stat().st_size // 4096, 512, 4096)
    (t / "run.db3-journal").write_bytes(h + bytes(512 - len(h)) + struct.pack(">I", 0x40000000 // 4096 + 1) + n + struct.pack(">II", len(n), sum(b - 256 if b > 127 else b for b in n) & 0xFFFFFFFF) + bytes.fromhex("d9d505f920a163d7"))
    code, out = quaill("drove", t / "run.db3")
    say(victim.is_file() and code == 2 and "names another file" in out, "a journal that names another file can't have that file deleted", (code, out))
    with open(t / "fast.mcap", "wb") as f:  # a speed that no arithmetic survives
        w = Writer(f)
        w.start()
        s = w.register_schema("geometry_msgs/msg/Twist", "jsonschema", b"{}")
        for topic in ("/nav/cmd_vel", "/cmd_vel"):
            c = w.register_channel(topic, "json", s)
            for k in range(600):
                at = 17 * 10**17 + k * 10**8
                body = {"linear": {"x": 1e300 if k % 7 else -1e299, "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": 0.1 * (k % 9)}}
                w.add_message(c, at, json.dumps(body).encode(), at)
        w.finish()
    code, out = quaill("drove", t / "fast.mcap")
    say(code == 0 and "checker's fault" not in out, "speeds of 1e300 don't stop the check", (code, out))
    # blanks of every kind can push a forged line onto a line of its own
    say(all(len(clean("a" + c * 300 + "b")) < 40 for c in " \u00a0\u3000\u2003\u3164\u2800"), "long blanks of any kind are shortened")
    say(all(c not in clean(f"a{c}b") for c in "\u061c\u202e\u200b\u2066\ufeff"), "marks that turn or hide writing are shown, not obeyed")
# a version of the mcap package that unpacks somewhere else must not read anything
code = """
import sys
sys.path.insert(0, sys.argv[1])
from mcap import reader
reader.SeekingReader.iter_messages = reader.NonSeekingReader.iter_messages = lambda self, *a, **k: iter([1])
from quaill.limits import limited_mcap
from quaill.mcapio import UnreadableLog
for _ in range(2):
    try:
        limited_mcap()
        print("read")
    except UnreadableLog as e:
        print("refused", e)
"""
got = subprocess.run([sys.executable, "-c", code, str(ROOT)], capture_output=True, text=True)
say(got.stdout.count("refused") == 2 and "read\n" not in got.stdout, "a version of the mcap package that goes past the limit isn't used", (got.stdout, got.stderr[-300:]))
print("\nhostile ok" if not bad else f"\n{bad} FAILED")
raise SystemExit(bool(bad))
