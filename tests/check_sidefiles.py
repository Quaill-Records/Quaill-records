"""A .db3 whose recorder crashed, and .db3 names SQLite addresses cannot carry. Run: python tests/check_sidefiles.py"""
import pathlib
import shutil
import sqlite3
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from quaill.inputs import open_log

bad = 0


def say(ok, text):
    global bad
    bad += not ok
    print("ok:" if ok else "FAIL:", text)


def fill(con, start, n):
    con.executemany("INSERT INTO messages(topic_id, timestamp, data) VALUES (1, ?, ?)", [(10**18 + k * 10**7, b"\0\1\0\0" + k.to_bytes(8, "little")) for k in range(start, start + n)])
    con.commit()


def meta(names):
    files = "".join(f"    - {n}\n" for n in names)
    return (
        "rosbag2_bagfile_information:\n  version: 5\n  storage_identifier: sqlite3\n  duration:\n    nanoseconds: 1\n  starting_time:\n    nanoseconds_since_epoch: 1000000000000000000\n"
        "  message_count: 300\n  topics_with_message_count:\n    - topic_metadata:\n        name: /t\n        type: std_msgs/msg/String\n        serialization_format: cdr\n        offered_qos_profiles: \"\"\n      message_count: 300\n"
        f"  compression_format: \"\"\n  compression_mode: \"\"\n  relative_file_paths:\n{files}"
    )


with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as d:
    d = pathlib.Path(d)
    con = sqlite3.connect(d / "live.db3")
    con.execute("CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT NOT NULL, type TEXT NOT NULL, serialization_format TEXT NOT NULL, offered_qos_profiles TEXT NOT NULL)")
    con.execute("CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER NOT NULL, timestamp INTEGER NOT NULL, data BLOB NOT NULL)")
    con.execute("INSERT INTO topics VALUES (1, '/t', 'std_msgs/msg/String', 'cdr', '')")
    fill(con, 0, 200)
    con.execute("PRAGMA journal_mode=WAL")
    con.execute("PRAGMA wal_autocheckpoint=0")
    fill(con, 200, 100)
    for name in ("whole", "cut", "bag", "bagcut", "odd #1 50%"):
        (d / name).mkdir()
        shutil.copyfile(d / "live.db3", d / name / "log.db3")
        if name not in ("cut", "bagcut"):
            shutil.copyfile(d / "live.db3-wal", d / name / "log.db3-wal")
        if name.startswith("bag") or name.startswith("odd"):
            (d / name / "metadata.yaml").write_text(meta(["log.db3"]), encoding="utf-8")
    con.close()
    for one, two, what in ((d / "whole/log.db3", d / "cut/log.db3", "single file"), (d / "bag", d / "bagcut", "bag folder")):
        before = {f.name: f.read_bytes() for f in (one if one.is_dir() else one.parent).iterdir()}
        a, b = open_log(str(one)), open_log(str(two))
        say(len(a.messages) == 300 and len(b.messages) == 200, f"{what}: the crashed recorder's last messages are read ({len(a.messages)}, without the side file {len(b.messages)})")
        say(a.sha256 != b.sha256 and any(f[0].endswith("-wal") for f in a.files) and "never closed" in a.kind, f"{what}: the side file is in the file hash and named")
        say(before == {f.name: f.read_bytes() for f in (one if one.is_dir() else one.parent).iterdir()}, f"{what}: nothing beside the log was written or changed")
    say(len(open_log(str(d / "odd #1 50%")).messages) == 300, "a folder name with # and %")
    for n in ("a#b.db3", "run%201.db3", "what now.db3"):
        shutil.copyfile(d / "cut/log.db3", d / n)
        say(len(open_log(str(d / n)).messages) == 200, f"file name {n}")
print("ok: sidefiles" if not bad else f"{bad} FAILED")
raise SystemExit(bool(bad))
