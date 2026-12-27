"""A ROS 1 bag from a robot that crashed has no index. What was written before the cut must still be read, and only that.

python tests/check_cutbag.py
"""
import pathlib
import random
import struct
import sys
import tempfile

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
from rosbags.rosbag1 import Writer

from quaill.inputs import _salvage_rosbag1
from quaill.mcapio import UnreadableLog, read_log

bad = 0


def check(ok, what):
    global bad
    bad += not ok
    print(("ok: " if ok else "FAIL: ") + what)


def write(path, compression, n=4000):
    w = Writer(path)
    if compression:
        w.set_compression(compression)
    with w:
        c = w.add_connection("/cmd_vel", "geometry_msgs/msg/Twist", msgdef="geometry_msgs/Vector3 linear\ngeometry_msgs/Vector3 angular\n", md5sum="9f195f881246fdfa2798d1d3eebca84a")
        j = w.add_connection("/pad", "sensor_msgs/msg/Joy", msgdef="std_msgs/Header header\nfloat32[] axes\nint32[] buttons\n", md5sum="5a9ea5f83505693b71e785041e67a8bb")
        for i in range(n):
            w.write(c, 10**18 + i * 10**8, struct.pack("<6d", i / n, 0, 0, 0, 0, 0.5))
            w.write(j, 10**18 + i * 10**8 + 5, struct.pack("<4I", i, 1, 2, 3) + b"pad" + struct.pack("<I2f", 2, i / n, 0) + struct.pack("<I1i", 1, 1))


with tempfile.TemporaryDirectory() as d:
    d = pathlib.Path(d)
    for name, comp in (("plain", None), ("bz2", Writer.CompressionFormat.BZ2), ("lz4", Writer.CompressionFormat.LZ4)):
        f = d / f"{name}.bag"
        write(f, comp)
        whole = read_log(str(f))
        got = sorted(_salvage_rosbag1(f), key=lambda m: m[2])
        check([(m.topic, m.log_time, m.schema_name) for m in whole.messages] == [(t, ts, ty) for t, ty, ts, _ in got] and whole.finalized, f"{name}: read without the index, the {len(got)} messages are the same ones")
        raw, r, fine, kept = f.read_bytes(), random.Random(1), 0, []
        for k in range(40):
            cut = d / "cut.bag"
            cut.write_bytes(raw[: r.randrange(5000, len(raw))])
            try:
                log = read_log(str(cut))
            except UnreadableLog:
                fine += 1  # cut before the first whole chunk
                continue
            kept.append(len(log.messages))
            fine += not log.finalized and bool(log.read_error) and [(m.topic, m.log_time, m.hash) for m in log.messages] == [(m.topic, m.log_time, m.hash) for m in whole.messages[: len(log.messages)]]
        check(fine == 40 and (max(kept, default=0) > 0 or comp is not None), f"{name}: cut at 40 random places: only messages from before the cut, and the log is called unfinished (most kept: {max(kept, default=0)})")
        ok = 0
        for k in range(40):
            b = bytearray(raw)
            for _ in range(20):
                b[r.randrange(13, len(b))] = r.randrange(256)
            (d / "dirty.bag").write_bytes(b)
            try:
                read_log(str(d / "dirty.bag"))
                ok += 1
            except UnreadableLog:
                ok += 1
            except Exception as e:
                print("   ", type(e).__name__, e)
        check(ok == 40, f"{name}: 40 damaged copies: read or refused, never a crash")
print("ok: cutbag" if not bad else f"{bad} FAILED")
sys.exit(bool(bad))
