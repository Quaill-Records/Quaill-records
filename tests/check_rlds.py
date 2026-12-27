"""rlds.py on generated TFRecord files. Run: python tests/check_rlds.py"""
import json, math, pathlib, random, struct, sys, tempfile
HERE = pathlib.Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
from quaill import rlds
from damage import answer, damaged, fuzz
from quaill.lerobot import render_dataset

bad = 0
def check(name, ok, saw=""):
    global bad
    bad += not ok
    print(("ok:   " if ok else "FAIL: ") + name + ("" if ok else f" ({str(saw)[:600]})"))

def vi(n):
    o = b""
    while n > 127: o += bytes([n & 127 | 128]); n >>= 7
    return o + bytes([n])
ld = lambda no, b: vi(no << 3 | 2) + vi(len(b)) + b
fl = lambda v: ld(2, ld(1, struct.pack(f"<{len(v)}f", *v)))
fl_loose = lambda v: ld(2, b"".join(vi(1 << 3 | 5) + struct.pack("<f", x) for x in v))  # each number on its own: allowed as well
it = lambda v: ld(3, ld(1, b"".join(vi(x & (1 << 64) - 1) for x in v)))
by = lambda v: ld(1, b"".join(ld(1, x) for x in v))
example = lambda f: ld(1, b"".join(ld(1, ld(1, k.encode()) + ld(2, v)) for k, v in f.items()))
def crc(b):  # the plain definition, bit by bit
    c = 0xFFFFFFFF
    for x in b:
        c ^= x
        for _ in range(8): c = c >> 1 ^ (0x82F63B78 if c & 1 else 0)
    c ^= 0xFFFFFFFF
    return struct.pack("<I", ((c >> 15 | c << 17) + 0xA282EAD8) & 0xFFFFFFFF)
def record(b): n = struct.pack("<Q", len(b)); return n + crc(n) + b + b"\0\0\0\0"
r = random.Random(3)
f32 = lambda x: struct.unpack("<f", struct.pack("<f", x))[0]
def arm(n=300, j=7):
    w = [[(r.uniform(.2, .6), r.uniform(.02, .08), r.uniform(0, 6)) for _ in range(3)] for _ in range(j)]
    return [tuple(f32(sum(a * math.sin(s * t + p) for a, s, p in q) + r.gauss(0, .0005)) for q in w) for t in range(n)]
flat = lambda v: [x for row in v for x in row]
def steps(v, **more):
    n = len(v)
    return {"steps/action": fl(flat([[x + .01 for x in p] for p in v])), "steps/observation/state": fl(flat(v)), "steps/observation/image": by([b"\xff\xd8" + r.randbytes(400)] * n),
            "steps/is_first": it([1] + [0] * (n - 1)), "steps/is_last": it([0] * (n - 1) + [1]), "steps/language_instruction": by([b"pick"] * n), "steps/language_embedding": fl([.5] * 32 * n), "episode_metadata/file_path": by([b"x"]), **more}

with tempfile.TemporaryDirectory() as t:
    t = pathlib.Path(t)
    def put(name, recs, **side):
        p = t / name; p.parent.mkdir(parents=True, exist_ok=True); p.write_bytes(b"".join(map(record, recs)))
        for k, v in side.items(): (p.parent / (k + ".json")).write_text(json.dumps(v))
        return p
    check("the checksum of the length is right (known value)", rlds.masked_crc(b"123456789") == ((0xE3069283 >> 15 | 0xE3069283 << 17) + 0xA282EAD8) & 0xFFFFFFFF)
    runs = [arm() for _ in range(6)]
    put("a/d-train.tfrecord-00000-of-00002", [example(steps(v)) for v in runs[:3]]); put("a/d-train.tfrecord-00001-of-00002", [example(steps(v)) for v in runs[3:]])
    d = mapped = rlds.read(str(t / "a"))
    check("episodes from two files, columns by name, numbers exact", d["columns"] == (["steps/action"], ["steps/observation/state"]) and len(d["names"]) == 6 and d["states"] == [x for v in runs for x in v] and not d["broken"], (d["columns"], d["names"], d["broken"]))
    a = answer(d, "a")
    check("the answer: nothing missing, no person", a["missing_time"]["answer"] == "none found" and not a["can_tell"] and "a.tfrecord" not in render_dataset(a), a["missing_time"])
    put("lost/x.tfrecord", [example(steps([p for p in v if r.random() > .06])) for v in runs]); a = answer(rlds.read(str(t / "lost")), "lost")
    check("lost frames are found", a["missing_time"]["answer"] == "missing", a["missing_time"])
    v = runs[0]; n = len(v)
    x = steps(v, **{"steps/action_dict/joint_position": fl_loose(flat(v)), "steps/action_dict/joint_velocity": fl(flat(v)), "steps/observation/joint_position": fl(flat(v)), "steps/observation/cartesian_position": fl(flat(v)), "steps/is_intervention": it([0] * 100 + [1] * (n - 100)), "episode_metadata/control_hz": fl([15.0])})
    d = rlds.read(str(put("droid/x.tfrecord", [example(x)])))
    check("DROID style: joints commanded with joints measured, their flag, their rate", d["columns"] == (["steps/action_dict/joint_position"], ["steps/observation/joint_position"]) and d["actions"] == v and sum(d["said"]) == n - 100 and d["fps"] == 15, (d["columns"], d["fps"]))
    one = [example({"action": fl(p), "observation/state": fl(p), "is_first": it([i % 100 == 0]), "is_last": it([i % 100 == 99]), "observation/image": by([b"x" * 99])}) for i, p in enumerate(v)]
    d = rlds.read(str(put("flat/x.tfrecord", one)))
    check("a record per step: put together to episodes", len(d["names"]) == 3 and d["actions"] == v, d["names"])
    r.shuffle(one); d = rlds.read(str(put("shuffled/x.tfrecord", one)))
    check("steps in shuffled order: said, not answered", not d["actions"] and "shuffled" in d["broken"][0], d["broken"])
    few = {k: q for k, q in steps(v).items() if "is_" not in k and "language_i" not in k}
    shape = lambda *s: {"tensor": {"shape": {"dimensions": [str(q) for q in s]}, "dtype": "float32"}}
    info = {"featuresDict": {"features": {"steps": {"sequence": {"feature": {"featuresDict": {"features": {"action": shape(7), "observation": {"featuresDict": {"features": {"state": shape(7)}}}}}}}}}}}
    d = rlds.read(str(put("shape/x.tfrecord", [example(few)], features=info)))
    check("without flags the number of steps comes from features.json", d["states"] == v, d["broken"])
    d = rlds.read(str(put("other/x.tfrecord", [example(few)], dataset_info={"fileFormat": "array_record"})))
    check("another file format: said", "array_record" in d["broken"][0], d["broken"])
    whole, rlds.mmap.mmap = rlds.mmap.mmap, lambda *a, **k: (_ for _ in ()).throw(OSError("no mapping here"))
    try: check("a file system that can't map files gives the same answer", rlds.read(str(t / "a")) == mapped)
    finally: rlds.mmap.mmap = whole
    d = rlds.read(str(put("none/x.tfrecord", [example({"image": by([b"x"]), "label": it([3])})])))
    check("no robot in it: nothing found", not d["actions"] and not d["broken"])
    (t / "a" / "d-train.tfrecord-00001-of-00002").write_bytes((t / "a" / "d-train.tfrecord-00001-of-00002").read_bytes()[:-5000]); d = rlds.read(str(t / "a"))
    check("a cut-off file is said, the other one answered", len(d["names"]) == 3 and "cut off" in d["broken"][0], d["broken"])
    deep = example(steps(v)); 
    for _ in range(3000): deep = ld(1, deep)
    d = rlds.read(str(put("deep/x.tfrecord", [deep, ld(1, ld(1, ld(1, b"k" * 5000)))]))); check("nested 3,000 deep: no crash", not d["actions"])
    base = [b"".join(map(record, [example(steps(q[:60])) for q in runs[:3]])), b"".join(map(record, one[:80]))]
    def write(q): p = t / "fuzz.tfrecord"; p.write_bytes(damaged(q.choice(base), q)); return str(p)
    f = fuzz(rlds.read, write, int(sys.argv[1]) if len(sys.argv) > 1 else 600)
    check(f"damaged files: no crash; slowest {f[1]} s, {f[2]} MB, {f[3]}", not f[0] and f[1] < 2 and f[2] < 100, f[0][:3])
print("\nrlds ok" if not bad else f"\n{bad} FAILED"); sys.exit(bool(bad))
