"""zarr_dir.py on generated stores. Run: python tests/check_zarr.py"""
import bz2, gzip, json, math, pathlib, random, struct, sys, tempfile, zipfile, zlib
HERE = pathlib.Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
import lz4.block, zstandard
from quaill import zarr_dir as Z
from damage import answer, damaged, fuzz

bad = 0
def check(name, ok, saw=""):
    global bad
    bad += not ok
    print(("ok:   " if ok else "FAIL: ") + name + ("" if ok else f" ({str(saw)[:600]})"))

r = random.Random(4)
f32 = lambda x: struct.unpack("<f", struct.pack("<f", x))[0]
def arm(n=700, j=7):
    w = [[(r.uniform(.2, .6), r.uniform(.02, .08), r.uniform(0, 6)) for _ in range(3)] for _ in range(j)]
    return [tuple(f32(sum(a * math.sin(s * t + p) for a, s, p in q) + r.gauss(0, .0005)) for q in w) for t in range(n)]

# ---- writers, written from the format descriptions, one number and one bit at a time ----
def shuffled(b, size): return b"".join(b[j::size] for j in range(size))
def bitshuffled(b, size):
    n = len(b) // size; out = b""
    if n % 8: return b  # as c-blosc 1.21 does (blosc/shuffle.c)
    for j in range(size):
        for bit in range(8):
            out += bytes(sum((b[(g * 8 + k) * size + j] >> bit & 1) << k for k in range(8)) for g in range(n // 8))
    return out + b[n * size :]
def blosc(b, how="lz4", mix=1, size=4, block=4096, split=True, store=False):
    head = lambda flags, packed: struct.pack("<4B3I", 2, 1, flags, size, len(b), block, packed)
    if store: return head(2, 16 + len(b)) + b
    code, pack = {"lz4": (1, lambda x: lz4.block.compress(x, store_size=False)), "zstd": (4, zstandard.compress), "zlib": (3, zlib.compress), "blosclz": (0, bytes)}[how]
    starts, out, count = [], b"", -(-len(b) // block)
    for i in range(count):
        x = b[i * block : (i + 1) * block]; whole = len(x) == block; starts.append(16 + 4 * count + len(out))
        if mix == 1: x = shuffled(x, size) if len(x) % size == 0 else x
        if mix == 2: x = bitshuffled(x, size)
        n = size if split and whole else 1
        for k in range(n):
            y = x[k * len(x) // n : (k + 1) * len(x) // n]; z = pack(y); z = z if len(z) < len(y) else y; out += struct.pack("<i", len(z)) + z
    return head(code << 5 | (mix == 1) | (4 if mix == 2 else 0) | (0 if split else 16), 16 + 4 * count + len(out)) + struct.pack(f"<{count}I", *starts) + out
L = {"f4": "f", "f8": "d", "i8": "q", "u1": "B", "f2": "e"}
def cells(v, chunks, full=True):
    wide = len(v[0]); a, b = chunks[0], chunks[1] if len(chunks) > 1 else 1
    for i in range(-(-len(v) // a)):
        for k in range(-(-wide // b)):
            yield (i, k), [[v[y][x] if y < len(v) and x < wide else 0 for x in range(k * b, k * b + b)] for y in range(i * a, i * a + a)]
def raw(c, t, end="<", F=False): q = [x for row in c for x in row] if not F else [row[x] for x in range(len(c[0])) for row in c]; return struct.pack(f"{end}{len(q)}{L[t]}", *q)
def v2(d, name, v, t="f4", chunks=None, comp=None, pack=bytes, end="<", sep=".", F=False, one=False, **more):
    chunks = chunks or (len(v), len(v[0])); chunks = chunks[:1] if one else chunks; p = d / name; p.mkdir(parents=True)
    for q in [d, *p.relative_to(d).parents]: (d / q / ".zgroup").write_text('{"zarr_format": 2}')
    (p / ".zarray").write_text(json.dumps({"zarr_format": 2, "shape": [len(v)] + [len(v[0])] * (not one), "chunks": chunks, "dtype": ("|" if t == "u1" else end) + t, "compressor": comp and {"id": comp}, "fill_value": 0, "order": "F" if F else "C", "filters": None, "dimension_separator": sep, **more}))
    for (i, k), c in cells(v, chunks): f = p / (str(i) if one else f"{i}{sep}{k}"); f.parent.mkdir(exist_ok=True); f.write_bytes(pack(raw(c, t, end, F)))
def v3(d, name, v, t, chunks, codecs, pack=bytes, end="<", inner=None, F=False):
    p = d / name; p.mkdir(parents=True); one = len(chunks) == 1
    for q in [d, *p.relative_to(d).parents]: (d / q / "zarr.json").write_text('{"zarr_format": 3, "node_type": "group", "attributes": {"control_freq": 10}}')
    codecs = [{"name": "bytes", "configuration": {"endian": "little" if end == "<" else "big"}}, *codecs]
    if F: codecs = [{"name": "transpose", "configuration": {"order": [1, 0]}}, *codecs]
    if inner: codecs = [{"name": "sharding_indexed", "configuration": {"chunk_shape": inner, "codecs": codecs, "index_codecs": [{"name": "bytes", "configuration": {"endian": "little"}}, {"name": "crc32c"}]}}]
    (p / "zarr.json").write_text(json.dumps({"zarr_format": 3, "node_type": "array", "shape": [len(v)] + [len(v[0])] * (not one), "data_type": {"f4": "float32", "i8": "int64"}[t], "chunk_grid": {"name": "regular", "configuration": {"chunk_shape": chunks}}, "chunk_key_encoding": {"name": "default", "configuration": {"separator": "/"}}, "fill_value": 0, "codecs": codecs}))
    for (i, k), c in cells(v, chunks):
        f = p / "c" / str(i) if one else p / "c" / str(i) / str(k); f.parent.mkdir(parents=True, exist_ok=True)
        if not inner: f.write_bytes(pack(raw(c, t, end, F))); continue
        b, idx = b"", []
        for _, s in cells(c, inner): z = pack(raw(s, t, end, F)); idx += [len(b), len(z)]; b += z
        f.write_bytes(b + struct.pack(f"<{len(idx)}Q", *idx) + b"\0\0\0\0")
def zipped(d, to):
    with zipfile.ZipFile(to, "w") as z:
        for f in sorted(d.rglob("*")):
            if f.is_file(): z.write(f, f.relative_to(d).as_posix())
    return to
crc = lambda b: b + b"\0\0\0\0"

with tempfile.TemporaryDirectory() as t:
    t = pathlib.Path(t); v = arm(); a = [tuple(f32(x + .01) for x in p) for p in v]; ends = [(200,), (450,), (700,)]
    for how, comp, pack in [("plain", None, bytes), ("zstd", "zstd", zstandard.compress), ("zlib", "zlib", zlib.compress), ("gzip", "gzip", gzip.compress), ("bz2", "bz2", bz2.compress), ("lz4", "lz4", lz4.block.compress),
            *[(f"blosc {c}, {['no shuffle', 'byte shuffle', 'bit shuffle'][m]}{'' if s else ', not split'}", "blosc", lambda b, c=c, m=m, s=s: blosc(b, c, m, split=s)) for c in ("lz4", "zstd", "zlib") for m in (0, 1, 2) for s in (True, False)], ("blosc, stored", "blosc", lambda b: blosc(b, store=True))]:
        d = t / f"v2-{how.replace(' ', '_').replace(',', '')}.zarr"
        v2(d, "data/action", a, chunks=(300, 7), comp=comp, pack=pack); v2(d, "data/state", v, chunks=(300, 7), comp=comp, pack=pack); v2(d, "meta/episode_ends", ends, "i8", one=True); v2(d, "data/img", [(1,)] * 700, "u1", comp="imagecodecs_jpegxl")
        x = Z.read(str(d)); check(f"v2, {how}: exact", x["actions"] == a and x["states"] == v and x["episodes"] == [0] * 200 + [1] * 250 + [2] * 250 and x["columns"] == (["action"], ["state"]), (x["broken"], x["columns"]))
    ans = answer(x, "x"); check("the answer: nothing missing", ans["missing_time"]["answer"] == "none found" and ans["episode_count"] == 3, ans["missing_time"])
    z = Z.read(str(zipped(d, t / "a.zarr.zip"))); check("the same in a .zarr.zip", z["actions"] == a and z["states"] == v, z["broken"])
    d = t / "odd.zarr"; v2(d, "data/action", a, "f8", (128, 3), end=">", sep="/"); v2(d, "data/state", v, chunks=(99, 7), F=True); v2(d, "meta/episode_ends", ends, "i8", one=True)
    x = Z.read(str(d)); check("big-endian, column order, chunks across the columns, / in the names: exact", x["actions"] == a and x["states"] == v, x["broken"])
    zs = [{"name": "zstd", "configuration": {"level": 3}}]
    d = t / "three.zarr"; v3(d, "data/action", a, "f4", (300, 7), zs, zstandard.compress); v3(d, "data/state", v, "f4", (400, 8), zs + [{"name": "crc32c"}], lambda b: crc(zstandard.compress(b)), inner=(100, 4)); v3(d, "meta/episode_ends", ends, "i8", (3,), [], end=">")
    x = Z.read(str(d)); check("v3, with zstd, checksums and shards: exact, and the rate it states", x["actions"] == a and x["states"] == v and x["fps"] == 10, (x["broken"], x["fps"]))
    d = t / "three2.zarr"; v3(d, "data/action", a, "f4", (300, 7), [{"name": "blosc"}], lambda b: blosc(b, "zstd", 2), F=True); v3(d, "meta/episode_ends", ends, "i8", (3,), [{"name": "gzip"}], gzip.compress)
    x = Z.read(str(d)); check("v3, blosc and turned around: exact; no positions, so none", x["actions"] == a and x["states"][0] == (), x["broken"])
    d = t / "umi.zarr"
    for k in ("robot0_eef_pos", "robot0_eef_rot_axis_angle", "robot0_demo_start_pose"): v2(d, f"data/{k}", [p[:3] for p in v])
    v2(d, "data/robot0_gripper_width", [p[:1] for p in v]); v2(d, "data/camera0_rgb", [(1, 2)] * 700, "u1", comp="imagecodecs_jpegxl", shape=[700, 224, 224, 3], chunks_=0); v2(d, "meta/episode_ends", ends, "i8", one=True)
    (d / "data/camera0_rgb/.zarray").write_text(json.dumps({"zarr_format": 2, "shape": [700, 224, 224, 3], "chunks": [1, 224, 224, 3], "dtype": "|u1", "compressor": {"id": "imagecodecs_jpegxl"}, "order": "C"}))
    x = Z.read(str(d)); ans = answer(x, "x"); check("UMI: no commands in it, the hand's position, and that is said", x["columns"][1] == ["robot0_eef_pos", "robot0_eef_rot_axis_angle", "robot0_gripper_width"] and "no commands" in x["notes"][0] and ans.get("measured") and ans["nothing_new"] == [], (x["columns"], x["notes"]))
    d = t / "groups"
    for i in range(12): v2(d / "all.zarr", f"demo_{i}/actions", a[: 50 + i]); v2(d / "all.zarr", f"demo_{i}/obs/joint_pos", v[: 50 + i]); v2(d / "all.zarr", f"demo_{i}/obs/joint_vel", v[: 50 + i])
    x = Z.read(str(d)); check("a group per episode, in number order", len(x["names"]) == 12 and x["names"][10] == "all.zarr:demo_10" and x["columns"] == (["actions"], ["obs/joint_pos"]) and len(x["actions"]) == 666, (x["names"], x["columns"]))
    def broke(name, f, word):
        d = t / name; v2(d, "data/action", a, chunks=(300, 7), comp="blosc", pack=blosc); v2(d, "data/state", v, chunks=(300, 7)); v2(d, "meta/episode_ends", ends, "i8", one=True); f(d); x = Z.read(str(d))
        check(f"{name}: said, no numbers made up", not x["actions"] and word in x["broken"][0], x["broken"])
    broke("a piece is gone.zarr", lambda d: (d / "data/action/1.0").unlink(), "missing")
    broke("the description of the commands is gone.zarr", lambda d: (d / "data/action/.zarray").unlink(), "action")
    broke("episodes longer than the data.zarr", lambda d: (d / "meta/episode_ends/0").write_bytes(struct.pack("<3q", 200, 450, 900)), "900")
    broke("ends that fall.zarr", lambda d: (d / "meta/episode_ends/0").write_bytes(struct.pack("<3q", 200, 100, 700)), "rise")
    broke("blosclz.zarr", lambda d: (d / "data/action/0.0").write_bytes(blosc(raw(a[:300], "f4"), "blosclz", store=False)), "blosclz")
    broke("huge.zarr", lambda d: (d / "data/action/.zarray").write_text(json.dumps({"shape": [10**12, 7], "chunks": [10**12, 7], "dtype": "<f4", "compressor": None})), "too big")
    broke("a bomb.zarr", lambda d: [(d / "data/action/.zarray").write_text((d / "data/action/.zarray").read_text().replace("blosc", "zstd")), (d / "data/action/0.0").write_bytes(zstandard.compress(bytes(400_000_000)))], "damaged")
    deep = t / "deep.zarr"; (deep / "/".join("x" * 30)).mkdir(parents=True); (deep / ".zgroup").write_text("{}"); x = Z.read(str(deep)); check("nested deep: nothing found, no crash", not x["actions"])
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 400
    s = [(20,), (45,), (60,)]
    for k, (comp, pack) in enumerate([("blosc", lambda b: blosc(b, "zstd", 2, block=512)), ("zstd", zstandard.compress)]): v2(t / f"s{k}.zarr", "data/action", a[:60], chunks=(25, 7), comp=comp, pack=pack); v2(t / f"s{k}.zarr", "data/state", v[:60], comp=comp, pack=pack); v2(t / f"s{k}.zarr", "meta/episode_ends", s, "i8", one=True)
    v3(t / "s2.zarr", "data/action", a[:60], "f4", (40, 7), zs, zstandard.compress, inner=(10, 7)); v3(t / "s2.zarr", "meta/episode_ends", s, "i8", (3,), [])
    whole = [{f.relative_to(t / f"s{k}.zarr"): f.read_bytes() for f in (t / f"s{k}.zarr").rglob("*") if f.is_file()} for k in range(3)]
    for k in range(3): (t / f"f{k}.zarr").mkdir()
    last = {}
    def write(q):  # one file of the store damaged; the one from before put right again
        k = q.randrange(3); d = t / f"f{k}.zarr"; f = q.choice(sorted(whole[k]))
        for g, b in (whole[k] if k not in last else {last[k]: whole[k][last[k]]}).items(): (d / g).parent.mkdir(parents=True, exist_ok=True); (d / g).write_bytes(b)
        (d / f).write_bytes(damaged(whole[k][f], q)); last[k] = f; return str(d)
    f = fuzz(Z.read, write, n); check(f"damaged folders: no crash; slowest {f[1]} s, {f[2]} MB, {f[3]}", not f[0] and f[1] < 3 and f[2] < 300, f[0][:3])
    zips = [zipped(t / f"s{k}.zarr", t / f"s{k}.zarr.zip").read_bytes() for k in range(3)]
    def write(q): p = t / "fuzz.zarr.zip"; p.write_bytes(damaged(q.choice(zips), q)); return str(p)
    f = fuzz(Z.read, write, n); check(f"damaged zips: no crash; slowest {f[1]} s, {f[2]} MB, {f[3]}", not f[0] and f[1] < 3 and f[2] < 300, f[0][:3])
print("\nzarr ok" if not bad else f"\n{bad} FAILED"); sys.exit(bool(bad))
