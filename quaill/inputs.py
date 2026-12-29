"""Every input the checker accepts, behind one function: open_log(path).

  robot.mcap                 single MCAP (rosbag2 Iron+, Foxglove SDK, mcap CLI, our generator)
  robot.mcap.zstd            a zstd-wrapped single file
  bag_dir/                   rosbag2 directory with metadata.yaml: storage mcap or sqlite3, split into
                             several files, file- or message-level zstd compression
  robot.db3                  a single rosbag2 SQLite file without its metadata.yaml
  robot.bag                  ROS 1 bag (read-only: hashed and timed; only motion commands, joystick and wheel odometry are decoded)

Memory: payload messages keep only their content hash and times. Message bytes are kept only for the
Quaill Records channels, small motion commands (checks/trace.py) and topics a profile needs to look inside. A multi-gigabyte bag still means a
multi-million-entry list, so this is "streams the bytes", not yet "constant memory".
"""
from __future__ import annotations

import hashlib
import io
import re
import shutil
import sqlite3
import tempfile
from collections import Counter
from contextlib import closing, contextmanager
from functools import partial
from pathlib import Path
from urllib.parse import quote

from .checks.described import worth_a_look
from .checks.motion import measured_imu, measured_motion, measured_place
from .checks.leadarm import may_be_arm
from .checks.stickmotor import may_be_motor
from .checks.trace import MAX_BYTES, may_be_command
from .checks.stated import fewer, holes, sender_stamp, skips, yaml_counts, yaml_types
from .limits import SPARE, WHOLE, Budget, Sound, here, limited_mcap, outside, unpack_file, unpacked, within
from .mcapio import CHAIN_TOPIC, CONTROL_TOPIC, MAGIC, MSG_DEFS, SESSION_TOPIC, LogFile, Msg, UnreadableLog, message_hash

QUAILL_TOPICS_SET = {CHAIN_TOPIC, CONTROL_TOPIC, SESSION_TOPIC, "/quaill/sources"}
ZSTD_MAGIC = b"\x28\xb5\x2f\xfd"
TYPE_DEFS = {name: text for (name, text) in MSG_DEFS.values()}  # ros2 type name -> ros2msg text (for bags without schema text)
_SEP = "=" * 80 + "\n"
_VEC3 = _SEP + "MSG: geometry_msgs/Vector3\nfloat64 x\nfloat64 y\nfloat64 z\n"
_TWIST = "geometry_msgs/Vector3 linear\ngeometry_msgs/Vector3 angular\n"
TYPE_DEFS["geometry_msgs/msg/Twist"] = _TWIST + _VEC3  # the standard motion commands and joystick, so command tracing works on sqlite bags too
TYPE_DEFS["geometry_msgs/msg/TwistStamped"] = (
    "std_msgs/Header header\ngeometry_msgs/Twist twist\n"
    + _SEP + "MSG: std_msgs/Header\nbuiltin_interfaces/Time stamp\nstring frame_id\n"
    + _SEP + "MSG: builtin_interfaces/Time\nint32 sec\nuint32 nanosec\n"
    + _SEP + "MSG: geometry_msgs/Twist\n" + _TWIST + _VEC3
)


TYPE_DEFS["sensor_msgs/msg/Joy"] = "std_msgs/Header header\nfloat32[] axes\nint32[] buttons\n" + _SEP + "MSG: std_msgs/Header\nbuiltin_interfaces/Time stamp\nstring frame_id\n" + _SEP + "MSG: builtin_interfaces/Time\nint32 sec\nuint32 nanosec\n"

_HEADER = _SEP + "MSG: std_msgs/Header\nbuiltin_interfaces/Time stamp\nstring frame_id\n" + _SEP + "MSG: builtin_interfaces/Time\nint32 sec\nuint32 nanosec\n"
TYPE_DEFS["sensor_msgs/msg/JointState"] = "std_msgs/Header header\nstring[] name\nfloat64[] position\nfloat64[] velocity\nfloat64[] effort\n" + _HEADER
TYPE_DEFS["trajectory_msgs/msg/JointTrajectory"] = (
    "std_msgs/Header header\nstring[] joint_names\ntrajectory_msgs/JointTrajectoryPoint[] points\n" + _HEADER
    + _SEP + "MSG: trajectory_msgs/JointTrajectoryPoint\nfloat64[] positions\nfloat64[] velocities\nfloat64[] accelerations\nfloat64[] effort\nbuiltin_interfaces/Duration time_from_start\n"
    + _SEP + "MSG: builtin_interfaces/Duration\nint32 sec\nuint32 nanosec\n"
)
TYPE_DEFS["std_msgs/msg/Float64MultiArray"] = (
    "std_msgs/MultiArrayLayout layout\nfloat64[] data\n"
    + _SEP + "MSG: std_msgs/MultiArrayLayout\nstd_msgs/MultiArrayDimension[] dim\nuint32 data_offset\n"
    + _SEP + "MSG: std_msgs/MultiArrayDimension\nstring label\nuint32 size\nuint32 stride\n"
)


def worth_keeping(topic: str, encoding: str, schema_name: str | None, data: bytes) -> bool:
    """may this message move a robot, or show who did?"""
    return worth_a_look(topic, encoding, schema_name, data) or may_drive(encoding, schema_name, data)


def may_drive(encoding: str, schema_name: str | None, data: bytes) -> bool:
    return may_be_command(encoding, schema_name, data) or (len(data) <= MAX_BYTES and may_be_arm(schema_name)) or may_be_motor(encoding, schema_name, data)


def _keep(keep_data_topics) -> set[str]:
    return QUAILL_TOPICS_SET | set(keep_data_topics or ())


def _sha_file(p: Path) -> tuple[str, int]:
    h = hashlib.sha256()
    n = 0
    with p.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
            n += len(chunk)
    return h.hexdigest(), n


def open_log(path: str, keep_data_topics=None) -> LogFile:
    p = Path(path)
    if not p.exists():
        raise UnreadableLog(f"no such file or directory: {path}")
    keep = _keep(keep_data_topics)
    if p.is_dir():
        return _read_rosbag2_dir(p, keep)
    if not p.is_file():  # a device name such as `con` on Windows "exists" but would block on read
        raise UnreadableLog(f"not a regular file or directory: {path}")
    with p.open("rb") as f:
        if f.read(7) == b"ULog\x01\x12\x35":
            raise UnreadableLog("this is a PX4 flight log: quaill drove reads those")
    name = p.name.lower()
    if name.endswith((".zstd", ".zst")):
        inside = name[: name.rfind(".")]
        if inside.endswith((".zstd", ".zst")):
            raise UnreadableLog("this log is packed twice. Unpack it once and give what comes out")
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
            inner = Path(td) / ("log" + Path(inside).suffix)  # never by the name that the sender chose
            unpack_file(p, inner)
            log = open_log(str(inner), keep_data_topics)
        sha, size = _sha_file(p)
        log.path, log.sha256, log.size, log.files = str(p), sha, size, [(str(p), sha, size)]
        log.kind += ", zstd-wrapped file"
        return log
    if name.endswith(".bag"):
        return _read_rosbag1(p, keep)
    if name.endswith(".db3"):
        return _read_sqlite_file(p, keep)
    return _read_mcap_file(p, keep)


# ---------------------------------------------------------------- MCAP ----------------------------------------------------------------
class UnlistedPart(Exception):
    pass


def _records(p: Path):
    """(kind, where it begins) of every record outside the chunks. Only the headers are read."""
    size = p.stat().st_size
    with p.open("rb") as f:
        at = len(MAGIC)
        while at + 9 <= size:
            f.seek(at)
            h = f.read(9)
            yield h[0], at
            at += 9 + int.from_bytes(h[1:], "little")


def _unlisted(p: Path, listed: set[int]) -> int:
    """Chunks, and messages outside any chunk, that the index at the end of the file doesn't name. Programs that go by the index never show them."""
    return sum(1 for kind, at in _records(p) if kind == 5 or (kind == 6 and at not in listed))


def beside_messages(p: Path) -> list[tuple[str, str]]:
    """(attachment or metadata, name) of what an MCAP file holds besides messages. No chain covers these. Not rosbag2's own note."""
    out = []
    with p.open("rb") as f:
        for kind, at in _records(p):
            if kind in (9, 12):  # attachment: two times, then the name; metadata: the name
                f.seek(at + 9 + (16 if kind == 9 else 0))
                name = f.read(min(int.from_bytes(f.read(4), "little"), 200)).decode("utf-8", "replace")
                if (kind, name) != (12, "rosbag2"):
                    out.append(("attachment" if kind == 9 else "metadata", name))
            if len(out) == 1000:
                break
    return out


def _iter_mcap(p: Path, keep: set[str], message_zstd: bool = False):
    """Returns (msgs, library, profile, has_summary, magic_ok, finalized, read_error, messages per topic as its summary says)."""
    from mcap.reader import make_reader

    size = p.stat().st_size
    with p.open("rb") as f:
        head = f.read(8)
        f.seek(max(0, size - 8))
        tail = f.read(8)
    magic_ok = head == MAGIC
    limited_mcap(size)
    budget = Budget(size)
    finalized = tail == MAGIC and size > 16

    msgs: list[Msg] = []
    library = profile = ""
    has_summary = False
    read_error, stated = None, Counter()

    def collect(reader, ordered: bool):
        for schema, channel, message in reader.iter_messages(log_time_order=ordered):
            data = bytes(message.data)
            if message_zstd:
                data = unpacked("zstd", data)
            budget.spend(data, 1)
            topic = channel.topic
            msgs.append(
                Msg(
                    topic=topic,
                    log_time=message.log_time,
                    publish_time=message.publish_time,
                    sequence=message.sequence,
                    hash=message_hash(topic, data), stamp=sender_stamp(channel.message_encoding, data, message.log_time),
                    data=data if topic in keep or worth_keeping(topic, channel.message_encoding, schema.name if schema else None, data) else None,
                    encoding=channel.message_encoding,
                    schema_name=schema.name if schema else None,
                    schema_encoding=schema.encoding if schema else None,
                    schema_data=schema.data if schema else None,
                    motion=measured_motion(channel.message_encoding, schema.name if schema else None, data), felt=measured_imu(channel.message_encoding, schema.name if schema else None, data), placed=measured_place(channel.message_encoding, schema.name if schema else None, data),
                )
            )

    try:
        with p.open("rb") as f:
            reader = make_reader(Sound(f))
            header = reader.get_header()
            library, profile = header.library, header.profile
            summary = reader.get_summary()
            has_summary = summary is not None
            if summary and summary.chunk_indexes:
                if len({c.chunk_start_offset for c in summary.chunk_indexes}) < len(summary.chunk_indexes):
                    raise UnlistedPart("the file's own index names the same part more than once")
                lost = _unlisted(p, {c.chunk_start_offset for c in summary.chunk_indexes})
                if lost:
                    raise UnlistedPart(f"the file's own index leaves out {lost} part(s) that hold messages")
            if summary and summary.statistics:
                for i, n in summary.statistics.channel_message_counts.items():
                    if i in summary.channels:
                        stated[summary.channels[i].topic] += n
            collect(reader, True)
    except UnreadableLog:
        raise
    except Exception as e:  # fall back to a straight stream read (cut-off files, no summary)
        msgs.clear()
        stated.clear()
        try:
            from mcap.reader import NonSeekingReader

            limited_mcap(size)
            budget = Budget(size)
            with p.open("rb") as f:
                collect(NonSeekingReader(Sound(f)), False)
        except UnreadableLog:
            raise
        except Exception as e2:
            if not msgs:
                if not magic_ok and what_is(p):
                    raise UnreadableLog(what_is(p)) from e
                if type(e).__name__ == "EndOfFile" or p.stat().st_size <= len(MAGIC) + 64:
                    if not p.stat().st_size:
                        raise UnreadableLog("this file is empty") from e
                    raise UnreadableLog(f"file ends before any complete record ({p.stat().st_size} bytes: the MCAP header at most); the recorder was probably killed before it wrote its first chunk") from e
                raise UnreadableLog(f"{type(e).__name__}: {e}") from e
            read_error = f"{type(e2).__name__}: {e2} (kept {len(msgs)} messages read before the error)"
        else:
            read_error = f"{type(e).__name__}: {e} (read as a stream instead)"
        msgs.sort(key=lambda m: m.log_time)
    return msgs, library, profile, has_summary, magic_ok, finalized, read_error, stated


def _read_mcap_file(p: Path, keep: set[str]) -> LogFile:
    msgs, library, profile, has_summary, magic_ok, finalized, err, stated = _iter_mcap(p, keep)
    sha, size = _sha_file(p)
    have = Counter(m.topic for m in msgs)
    return LogFile(
        path=str(p), size=size, sha256=sha, magic_ok=magic_ok, finalized=finalized, has_summary=has_summary, library=library, profile=profile,
        messages=msgs, topic_counts=have, read_error=err, kind="mcap file", files=[(str(p), sha, size)], counted=fewer(stated, have),
    )


# ---------------------------------------------------------------- rosbag2 directory ----------------------------------------------------------------
def what_is(p: Path) -> str:
    """a word on what the caller gave instead of a robot log, and what to do about it; empty when that isn't clear"""
    try:
        if p.is_dir():
            if (p / "meta" / "info.json").is_file():
                return ". It is a LeRobot dataset: use 'quaill drove' for it"
            sets = sum((x / "meta" / "info.json").is_file() for x in p.iterdir() if x.is_dir())
            if sets:
                return f". It holds {sets} LeRobot dataset(s): give one or more of them to 'quaill drove'"
            if (p.parent / "meta" / "info.json").is_file():
                return f". It is a part of a LeRobot dataset: give {p.parent} to 'quaill drove'"
            logs = sorted(x.name for x in p.iterdir() if x.suffix.lower() in (".mcap", ".db3", ".bag"))
            return f". It holds {len(logs)} log file(s): give one, such as {logs[0]}, or give 'quaill drove' the whole folder" if logs else ""
        with p.open("rb") as f:
            head = f.read(12)
    except OSError:
        return ""
    if head[:4] == b"PK\x03\x04":
        return "This is a zip file. Unpack it and give the log inside"
    if head[4:8] == b"ftyp" or head[:4] in (b"RIFF", b"\x1aE\xdf\xa3"):
        return "This is a video or sound file, not a robot log"
    if head[:4] == b"PAR1":
        return "This is one file of a LeRobot dataset. Give the folder that holds meta/info.json to 'quaill drove'"
    if head[:4] == b"FMT," or head[:4] == b"FMT ":
        return "This is an ArduPilot log turned into text. Give 'quaill drove' the .bin file that it was made from"
    if p.suffix.lower() == ".tlog":
        return "This is what a ground station received by radio, not the autopilot's own log. Give 'quaill drove' the .bin or .ulg file from the vehicle"
    if head and not head.startswith(MAGIC[:5]):
        return "This is not a robot log. Quaill Records reads .mcap, .db3, ROS 1 .bag and rosbag2 folders; 'quaill drove' also reads flight logs and LeRobot datasets"
    return ""


MOST_YAML = 2_000_000  # bytes; the longest one seen has a few hundred thousand


def _load_metadata(p: Path) -> dict:
    yp = p / "metadata.yaml"
    if not here(yp) or not yp.is_file():
        raise UnreadableLog(f"{p} is a folder, but neither a ROS 2 bag (no metadata.yaml) nor a dataset that this program knows (LeRobot, RLDS, Zarr)" + what_is(p))
    try:
        from ruamel.yaml import YAML

        text = yp.read_text(encoding="utf-8") if yp.stat().st_size < MOST_YAML else ""
        if not text or len(re.findall(r"<<|!!", text)) > 20 or re.search(r"^\ufeff?%", text, re.M):  # a few such words can stand for more lists than fit into memory, and a line with % turns on the old rules, by which 1:10:10 is one number; no recorder writes them
            raise ValueError("not as a recorder writes it" if text else "it is empty, or far too long")
        d = YAML(typ="safe").load(text)
    except Exception as e:
        raise UnreadableLog(f"cannot parse {yp}: {' '.join(str(e).split())}") from e
    info = d.get("rosbag2_bagfile_information") if isinstance(d, dict) else None
    if not isinstance(info, dict):
        raise UnreadableLog(f"{yp} has no rosbag2_bagfile_information section")
    return info


def _bag_files(p: Path, info: dict) -> list[Path]:
    lists = lambda k: x if isinstance(x := info.get(k), list) else []  # noqa: E731
    out = []
    for r in lists("relative_file_paths") or [f["path"] for f in lists("files") if isinstance(f, dict) and "path" in f]:
        cand = within(p, r)
        if not cand:
            raise UnreadableLog(f"bag file listed in metadata.yaml is missing from the bag's own folder: {str(r)[:200] if isinstance(r, str) else 'not a name'}")
        out.append(cand)
    if not out:
        raise UnreadableLog("metadata.yaml lists no bag files")
    if len({(s.st_dev, s.st_ino) for s in (f.stat() for f in out)}) < len(out):  # each would be copied, unpacked and counted again
        raise UnreadableLog("metadata.yaml lists the same bag file more than once")
    return out


def _combined_sha(files: list[tuple[str, str, int]]) -> str:
    if len(files) == 1:
        return files[0][1]
    h = hashlib.sha256()
    for _, sha, _ in files:
        h.update(bytes.fromhex(sha))
    return h.hexdigest()


def _side_files(p: Path) -> list[Path]:
    """What a recorder that never closed its .db3 leaves beside it: messages not yet moved into the main file (-wal),
    or the way back out of a half-written change (-journal)."""
    return [f for f in (Path(f"{p}-wal"), Path(f"{p}-journal")) if here(f) and f.is_file() and f.stat().st_size]


def _no_pointer(side: Path) -> None:
    """A -journal may end in the name of a second journal, anywhere on this or another computer. SQLite looks for that file, and deletes it once
    the change is undone. Only a change to several databases at once has one, which no recorder makes."""
    with side.open("rb") as f:
        f.seek(max(0, side.stat().st_size - 8))
        if side.name.endswith("-journal") and f.read(8) == b"\xd9\xd5\x05\xf9\x20\xa1\x63\xd7":
            raise UnreadableLog(f"{side.name} names another file, which SQLite would delete. No recorder writes that, so the log wasn't opened")


@contextmanager
def _settled(files: list[Path]):
    """The .db3 files ready to be read, the side files' content included. SQLite writes next to a file it settles, so that
    happens on a copy: the log's own folder is never touched. Without side files there is no copy. The copies are numbered:
    a name that the sender of a log chose never decides where something is written."""
    if not any(_side_files(f) for f in files):
        yield files
        return
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
        if sum(x.stat().st_size for f in files for x in (f, *_side_files(f))) > shutil.disk_usage(td).free - SPARE:
            raise UnreadableLog("there isn't enough room on the disk to copy this log")
        for n, f in enumerate(files):
            to = Path(td) / f"{n}.db3"
            shutil.copyfile(f, to)
            sides = _side_files(f)
            for x in sides:
                _no_pointer(x)
                shutil.copyfile(x, f"{to}{str(x)[len(str(f)):]}")
            if sides:
                con = sqlite3.connect(to)
                try:
                    con.execute("PRAGMA wal_checkpoint(TRUNCATE)").fetchall()
                    con.execute("SELECT count(*) FROM sqlite_master").fetchall()
                finally:
                    con.close()
        yield [Path(td) / f"{n}.db3" for n in range(len(files))]


def _address(p: Path) -> str:
    """for SQLite, read-only. Two more slashes for a file on another computer, which begins with two of its own"""
    name = p.as_posix()
    return f"file:{'//' if name.startswith('//') else ''}{quote(name)}?mode=ro&immutable=1"


def _open_db3(p: Path) -> sqlite3.Connection:
    """The recorder's two tables have to be plain ones: a view or a computed column by the same name could hand out rows without end"""
    con = sqlite3.connect(_address(p), uri=True)
    try:
        for kind, sql in con.execute("SELECT type, sql FROM sqlite_master WHERE lower(name) IN ('topics', 'messages')").fetchall():
            if kind != "table" or re.search(r"\bVIRTUAL\b|\bAS\b", str(sql), re.I):
                raise UnreadableLog("its tables aren't those of a ROS 2 recorder")
    except BaseException:
        con.close()
        raise
    return con


MOST_TOPICS = 100_000


def _counted(p: Path) -> int:
    """How many messages the database holds. The pages of a damaged or made-up file can lead back to themselves, and SQLite would walk them for
    ever: then the numbers of the rows don't rise. NOT INDEXED: by way of the table, because an index can be made up as well."""
    with closing(_open_db3(p)) as con:
        n, before = 0, None
        for (i,) in con.execute("SELECT rowid FROM messages NOT INDEXED"):
            if before is not None and i <= before:
                raise UnreadableLog("its pages lead back to themselves, so it is damaged, or was made to keep a reader busy")
            n, before = n + 1, i
    return n


def _topics(con) -> list[tuple]:
    rows = con.execute("SELECT id, name, type, serialization_format FROM topics NOT INDEXED LIMIT ?", (MOST_TOPICS + 1,)).fetchall()
    if len(rows) > MOST_TOPICS:
        raise UnreadableLog(f"it lists more than {MOST_TOPICS:,} topics, as no robot has")
    return rows


def _messages(con, n: int, size: int):
    """(topic's number, time, bytes) of the n messages, in the order of time"""
    budget, rows = Budget(size), "SELECT topic_id, timestamp, data FROM messages ORDER BY timestamp, id"
    if any("TEMP B-TREE" in str(x) for x in con.execute(f"EXPLAIN QUERY PLAN {rows}")):  # no index: SQLite would first write every message to the disk, sorted
        one = "SELECT topic_id, timestamp, data FROM messages WHERE rowid = ?"
        found = (con.execute(one, r).fetchone() for r in con.execute("SELECT rowid FROM messages NOT INDEXED ORDER BY timestamp, id").fetchall())
    else:
        found = con.execute(rows)
    for k, (i, ts, raw) in enumerate(found):
        if k >= n:
            raise UnreadableLog("its index lists more messages than there are, so it is damaged, or was made to keep a reader busy")
        raw = budget.spend(bytes(raw), 1)  # rows can share their bytes, too
        yield i, int(ts), budget.spend(unpacked("zstd", raw)) if raw[:4] == ZSTD_MAGIC else raw  # packed one by one; no metadata.yaml tells us in a single file, so sniff


SIDE_WORDS = "; the recorder never closed this log: what it left in {} was read and is part of the file hash"


def _read_rosbag2_dir(p: Path, keep: set[str]) -> LogFile:
    info = _load_metadata(p)
    word = lambda k: x if isinstance(x := info.get(k), str) else ""  # noqa: E731  anything else can be endless when written out
    storage, cmode, cfmt = (word(k).lower() for k in ("storage_identifier", "compression_mode", "compression_format"))
    files = _bag_files(p, info)
    sides = [x for f in files for x in _side_files(f)] if storage == "sqlite3" else []
    file_rows = [(str(f), *_sha_file(f)) for f in files + sides]
    distro = word("ros_distro")
    desc = f"rosbag2 directory, {storage}, {len(files)} file(s)" + (f", {cmode} compression ({cfmt})" if cmode and cmode != "none" else "") + (f", ros_distro {distro}" if distro else "")
    if far := [f.name for f in files if outside(f, p)]:
        desc += f"; {', '.join(far[:5])}{' and others' if len(far) > 5 else ''}: only a link here, the file lies outside this folder"

    msgs: list[Msg] = []
    if storage == "mcap":
        libs, errors = set(), []
        finalized_all = magic_all = told = True
        stated: Counter = Counter()
        for f in files:
            src = f
            td = None
            if cmode == "file":
                td = tempfile.TemporaryDirectory(ignore_cleanup_errors=True)
                src = Path(td.name) / "log.mcap"
            try:
                if td:
                    unpack_file(f, src)
                part, library, _, _, magic_ok, finalized, err, own = _iter_mcap(src, keep, message_zstd=(cmode == "message"))
            finally:
                if td:
                    td.cleanup()
            msgs.extend(part)
            stated.update(own)
            told &= bool(own)
            if library:
                libs.add(library)
            finalized_all &= finalized
            magic_all &= magic_ok
            if err:
                errors.append(f"{f.name}: {err}")
        msgs.sort(key=lambda m: m.log_time)
        have = Counter(m.topic for m in msgs)
        return LogFile(
            path=str(p), size=sum(r[2] for r in file_rows), sha256=_combined_sha(file_rows), magic_ok=magic_all, finalized=finalized_all, has_summary=True,
            library="; ".join(sorted(libs)), profile="ros2", messages=msgs, topic_counts=have,
            read_error="; ".join(errors) or None, kind=desc, files=file_rows, counted={} if errors else fewer(yaml_counts(info), have) or (fewer(stated, have) if told else {}),
        )
    if storage == "sqlite3":
        counts: Counter = Counter()
        gone, freed = [], 0
        types: dict[str, tuple[str, str]] = {}

        def take(topic: str, mtype: str, fmt: str, ts: int, data: bytes) -> None:
            counts[topic] += 1
            schema_text = TYPE_DEFS.get(mtype)
            msgs.append(
                Msg(
                    topic=topic, log_time=ts, publish_time=ts, sequence=counts[topic], hash=message_hash(topic, data), stamp=sender_stamp(fmt, data, ts),
                    motion=measured_motion(fmt, mtype, data), felt=measured_imu(fmt, mtype, data), placed=measured_place(fmt, mtype, data), data=data if topic in keep or worth_keeping(topic, fmt, mtype, data) else None, encoding=fmt, schema_name=mtype,
                    schema_encoding="ros2msg" if schema_text else None, schema_data=schema_text.encode() if schema_text else None,
                )
            )

        try:
            with _settled(files) as at:
                for f in at:
                    if cmode == "file":
                        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as td:
                            unpack_file(f, Path(td) / "log.db3")
                            n = _counted(Path(td) / "log.db3")
                            a, b = _holes(Path(td) / "log.db3")
                            for row in _rows(Path(td) / "log.db3", types, n):
                                take(*row)
                    else:
                        n = _counted(f)
                        a, b = _holes(f)
                        for row in _rows(f, types, n):
                            take(*row)
                    gone, freed = gone + a, freed + b
        except UnreadableLog:
            raise
        except Exception as e:
            raise UnreadableLog(f"could not read {p}: {type(e).__name__}: {e}") from e
        msgs.sort(key=lambda m: m.log_time)
        said = yaml_types(info)
        told_of = {t: n for t, n in yaml_counts(info).items() if t not in types or t not in said or said[t] == types[t]}  # listed as something else is as good as not listed
        return LogFile(
            path=str(p), size=sum(r[2] for r in file_rows), sha256=_combined_sha(file_rows), magic_ok=True, finalized=True, has_summary=True,
            library="rosbag2 sqlite3 storage" + (f" ({distro})" if distro else ""), profile="ros2", messages=msgs, topic_counts=Counter(m.topic for m in msgs),
            read_error=None, kind=desc + (SIDE_WORDS.format(", ".join(x.name for x in sides)) if sides else "") + "; no schema text in sqlite bags: only Quaill Records' own types, motion commands, joystick and wheel odometry are decoded", files=file_rows, gone=gone, freed=freed, counted=fewer(told_of, counts),
        )
    raise UnreadableLog(f"unknown rosbag2 storage plugin '{storage}'")


# ---------------------------------------------------------------- single .db3 ----------------------------------------------------------------
def _rows(p: Path, types: dict[str, tuple[str, str]], n: int):
    """(topic, type, encoding, time, bytes) of every message in the database. Never by way of metadata.yaml: ROS and most readers silently skip a topic
    that this text file doesn't name, or names with another type, so whoever takes the joystick out of it would hide it. Fills types."""
    with closing(_open_db3(p)) as con:
        topics = {i: (name, mtype, fmt or "cdr") for i, name, mtype, fmt in _topics(con)}
        types.update({n: (t, f) for n, t, f in topics.values()})
        for i, ts, raw in _messages(con, n, p.stat().st_size):
            yield *topics.get(i, (f"topic#{i}", "", "cdr")), ts, raw


def _holes(p: Path) -> tuple[list, int]:
    try:
        with closing(_open_db3(p)) as con:
            return holes(con)
    except (UnreadableLog, sqlite3.Error, TypeError, ValueError):
        return [], 0  # a table that isn't the recorder's


def _read_sqlite_file(p: Path, keep: set[str]) -> LogFile:
    try:
        with _settled([p]) as (at,), closing(_open_db3(at)) as con:
            n = _counted(at)
            topics = {row[0]: (row[1], row[2], row[3]) for row in _topics(con)}
            msgs: list[Msg] = []
            counts: Counter = Counter()
            gone, freed = _holes(at)
            for topic_id, ts, data in _messages(con, n, at.stat().st_size):
                name, mtype, fmt = topics.get(topic_id, (f"topic#{topic_id}", "", "cdr"))
                counts[name] += 1
                schema_text = TYPE_DEFS.get(mtype)
                msgs.append(
                    Msg(
                        topic=name, log_time=int(ts), publish_time=int(ts), sequence=counts[name], hash=message_hash(name, data), stamp=sender_stamp(fmt or "cdr", data, int(ts)),
                        motion=measured_motion(fmt or "cdr", mtype, data), felt=measured_imu(fmt or "cdr", mtype, data), placed=measured_place(fmt or "cdr", mtype, data), data=data if name in keep or worth_keeping(name, fmt or "cdr", mtype, data) else None, encoding=fmt or "cdr", schema_name=mtype,
                        schema_encoding="ros2msg" if schema_text else None, schema_data=schema_text.encode() if schema_text else None,
                    )
                )
    except UnreadableLog:
        raise
    except Exception as e:
        raise UnreadableLog(f"not a readable rosbag2 sqlite3 file: {type(e).__name__}: {e}") from e
    rows_ = [(str(f), *_sha_file(f)) for f in [p, *_side_files(p)]]
    sha, size = _combined_sha(rows_), sum(r[2] for r in rows_)
    return LogFile(
        path=str(p), size=size, sha256=sha, magic_ok=True, finalized=True, has_summary=True, library="rosbag2 sqlite3 storage (single file, no metadata.yaml)",
        profile="ros2", messages=msgs, topic_counts=Counter(m.topic for m in msgs), read_error=None,
        kind="rosbag2 sqlite3 file" + (SIDE_WORDS.format(", ".join(Path(r[0]).name for r in rows_[1:])) if rows_[1:] else "") + "; no schema text: only Quaill Records' own types, motion commands, joystick and wheel odometry are decoded", files=rows_, gone=gone, freed=freed,
    )


# ---------------------------------------------------------------- ROS 1 ----------------------------------------------------------------
def _bag1_fields(h: bytes) -> dict[str, bytes]:
    out, p = {}, 0
    while p + 4 <= len(h):
        n = int.from_bytes(h[p : p + 4], "little")
        k, _, v = h[p + 4 : p + 4 + n].partition(b"=")
        out[k.decode("latin1")] = v
        p += 4 + n
    return out


BAG1_MAX_RECORD = 1 << 30
BAG1_WHOLE = WHOLE // 4  # ROS 1 also packs with bz2, which unpacks fifty times as slowly


def _salvage_rosbag1(p: Path):
    """(topic, type, time, bytes) for every message before the cut. A recorder that was killed never wrote the index
    a ROS 1 bag is normally opened through; the messages are still there, one after another. Raises nothing on a cut."""
    conns: dict[bytes, tuple[str, str]] = {}
    budget = Budget(p.stat().st_size, BAG1_WHOLE)

    def take(h, d):
        op = h.get("op", b"\0")[0]
        if op == 7 and h["conn"] not in conns:
            conns[h["conn"]] = (h["topic"].decode(), _bag1_fields(d)["type"].decode().replace("/", "/msg/", 1))
        elif op == 2 and h["conn"] in conns:
            t = h["time"]
            return (*conns[h["conn"]], int.from_bytes(t[:4], "little") * 1_000_000_000 + int.from_bytes(t[4:8], "little"), d)
        return None

    def record(read):
        def part():
            size = read(4)
            n = int.from_bytes(size, "little")
            if len(size) < 4 or n > BAG1_MAX_RECORD:
                return None
            data = read(n)
            return data if len(data) == n else None

        h = part()
        d = part() if h is not None else None
        return None if d is None else (_bag1_fields(h), d)

    with p.open("rb") as f:
        if not f.readline(64).startswith(b"#ROSBAG V2.0"):
            raise UnreadableLog("not a ROS 1 bag (version 2.0)")
        while (r := record(f.read)) is not None:
            h, d = r
            if h.get("op") != b"\x05":
                m = take(h, d)
                if m:
                    budget.spend(b"", 1)
                    yield m
                continue
            try:
                kind = h.get("compression", b"none")
                d = unpacked(kind.decode("latin1"), d)
            except Exception:
                continue  # one damaged chunk; the next may be whole
            budget.spend(d)
            inner = io.BytesIO(d)
            while (r2 := record(inner.read)) is not None:
                if "op" not in r2[0]:  # no record is without it: zeros, or damage
                    break
                budget.spend(b"", 1)
                m = take(*r2)
                if m:
                    yield m


def _headed(definition: str) -> bool:
    """does a ROS 1 message begin with a header, and so with its sender's number?"""
    lines = (x.split("#")[0].split() for x in definition.splitlines())
    first = next((x for x in lines if x and "=" not in "".join(x)), [""])
    return first[0] in ("Header", "std_msgs/Header", "roslib/Header")


class _Chunks:
    """The library unpacks a chunk again whenever the order of time comes back to it. The last few are kept here, and all together have a limit."""

    def __init__(self, size: int):
        self.budget, self.last = Budget(size, BAG1_WHOLE), {}

    def unpack(self, kind: str, b: bytes) -> bytes:
        if kind == "none":
            return self.budget.spend(b)
        key = hashlib.sha256(b).digest()
        if key in self.last:
            out = self.last.pop(key)
        else:
            out = self.budget.spend(unpacked(kind, b))
            while self.last and sum(map(len, self.last.values())) + len(out) > 1 << 26 or len(self.last) > 63:
                self.last.pop(next(iter(self.last)))
        self.last[key] = out
        return out


def _read_rosbag1(p: Path, keep: set[str]) -> LogFile:
    try:
        from rosbags.rosbag1 import Reader as Plain
        from rosbags.rosbag1.reader import bz2_decompress, lz4_decompress
    except Exception as e:  # pragma: no cover
        raise UnreadableLog(f"reading ROS 1 bags needs the 'rosbags' package: {e}") from e

    class Reader(Plain):
        def read_chunk_info(self):
            c = super().read_chunk_info()
            if c.pos in (seen := self.__dict__.setdefault("named", set())):  # its index would be read again each time
                raise ValueError("the bag's list of chunks names the same one twice")
            seen.add(c.pos)
            return c

    msgs: list[Msg] = []
    counts: Counter = Counter()
    numbers: dict[str, list[tuple[int, int]]] = {}
    headed: dict[int, bool] = {}
    cut = None
    try:
        with Reader(p) as r:
            names, chunks, budget = {bz2_decompress: "bz2", lz4_decompress: "lz4"}, _Chunks(p.stat().st_size), Budget(p.stat().st_size)
            for at, c in r.chunks.items():  # with a limit on what they unpack to
                r.chunks[at] = c._replace(decompressor=partial(chunks.unpack, names.get(c.decompressor, "none")))
            for conn, ts, raw in r.messages():
                topic = conn.topic
                data = budget.spend(bytes(raw), 1)
                counts[topic] += 1
                if conn.id not in headed:
                    headed[conn.id] = _headed(str(getattr(conn.msgdef, "data", conn.msgdef)))
                if headed[conn.id] and len(data) >= 16:
                    numbers.setdefault(f"{topic}\0{conn.id}", []).append((int.from_bytes(data[:4], "little"), ts))
                msgs.append(Msg(topic=topic, log_time=ts, publish_time=ts, sequence=counts[topic], stamp=sender_stamp("ros1", data, ts) if headed[conn.id] else 0, hash=message_hash(topic, data), data=data if topic in keep or worth_keeping(topic, "ros1", conn.msgtype, data) else None, encoding="ros1", schema_name=conn.msgtype, schema_data=str(getattr(conn.msgdef, "data", conn.msgdef)).encode() if topic in keep else None, motion=measured_motion("ros1", conn.msgtype, data), felt=measured_imu("ros1", conn.msgtype, data), placed=measured_place("ros1", conn.msgtype, data)))
    except UnreadableLog:
        raise
    except Exception as e:
        msgs.clear()
        counts.clear()
        try:
            for topic, mtype, ts, data in _salvage_rosbag1(p):
                counts[topic] += 1
                msgs.append(Msg(topic=topic, log_time=ts, publish_time=ts, sequence=counts[topic], hash=message_hash(topic, data), data=data if topic in keep or worth_keeping(topic, "ros1", mtype, data) else None, encoding="ros1", schema_name=mtype, motion=measured_motion("ros1", mtype, data), felt=measured_imu("ros1", mtype, data), placed=measured_place("ros1", mtype, data)))
        except UnreadableLog:
            raise
        except Exception:
            pass  # whatever came before the damage is kept
        if not msgs:
            raise UnreadableLog(f"not a readable ROS 1 bag, and no message could be saved from it: {type(e).__name__}: {e}") from e
        cut = f"{type(e).__name__}: {e} (the bag was never closed or is cut off; kept the {len(msgs)} messages before the cut)"
    msgs.sort(key=lambda m: m.log_time)
    sha, size = _sha_file(p)
    return LogFile(
        path=str(p), size=size, sha256=sha, magic_ok=True, finalized=cut is None, has_summary=cut is None, library="ROS 1 rosbag", profile="ros1",
        messages=msgs, topic_counts=Counter(m.topic for m in msgs), read_error=cut,
        kind="ROS 1 bag (read-only: a ROS 1 robot carries no Quaill Records channels, so integrity and control are not assessable)", files=[(str(p), sha, size)], skips=skips(numbers),
    )
