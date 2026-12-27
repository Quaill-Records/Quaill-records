"""python tests/check_delivery.py [damaged files]   Do a dataset's list, rows, videos and clock agree? Its videos here are only tables of contents."""
import io, json, pathlib, random, struct, sys, tempfile, time
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
from quaill.checks.delivery import altered, clocks, delivery, delivery_lines, faults, figures
from quaill.mp4 import NotMp4, contents
bad = 0
def check(n, ok, saw=""):
    global bad; bad += not ok; print("ok:  " if ok else "FAIL:", n, "" if ok else saw)

def box(k, *b): b = b"".join(b); return struct.pack(">I4s", 8 + len(b), k) + b
def mp4(times, scale=30, tail=b"\0" * 5000, front=False, kind=b"vide", more=b"", v1=False):
    head = b"\1\0\0\0" + struct.pack(">QQIQ", 0, 0, scale, sum(times)) if v1 else b"\0" * 12 + struct.pack(">II", scale, sum(times))
    runs = []
    for t in times:
        if runs and runs[-1][1] == t: runs[-1][0] += 1
        else: runs.append([1, t])
    stbl = box(b"stbl", box(b"stts", b"\0" * 4, struct.pack(">I", len(runs)), *(struct.pack(">II", *r) for r in runs)), box(b"stsz", b"\0" * 8, struct.pack(">I", len(times)), b"\0\0\0\1" * len(times)))
    trak = lambda k, s: box(b"trak", box(b"mdia", box(b"mdhd", head, b"\0" * 4), box(b"hdlr", b"\0" * 8, k, b"\0" * 12), box(b"minf", s)))
    moov = box(b"moov", box(b"mvhd", b"\0" * 100), trak(b"soun", box(b"stbl")), trak(kind, stbl), more); data = box(b"mdat", tail)
    return box(b"ftyp", b"isom\0\0\0\0") + (moov + data if front else data + moov)
def read(b): return contents(io.BytesIO(b), len(b))
def says(b):
    try: return read(b)
    except NotMp4 as e: return str(e)

for n, k in (("contents at the end", {}), ("contents first", {"front": True}), ("64-bit times", {"v1": True})):
    r = read(mp4([1] * 300, **k)); check(f"video, {n}: 300 pictures in 10 s", r["frames"] == 300 and r["seconds"] == 10 and not r["uneven"], r)
check("33, 33, 34 ms is even", not read(mp4([33, 33, 34] * 50, 1000))["uneven"])
check("a stretch at another rate is not", read(mp4([1] * 90 + [4] * 10))["uneven"] == 0.1)
big = mp4([1] * 9); big = big.replace(struct.pack(">I4s", 5008, b"mdat"), struct.pack(">I4sQ", 1, b"mdat", 5016)); check("a box with a 64-bit length", read(big)["frames"] == 9)
for n, b, w in (("cut off", mp4([1] * 300)[:-50], "cut off"), ("no contents", mp4([1] * 9)[:3000], "cut off"), ("not a video", b"PK\3\4" + b"x" * 99, "not an MP4"), ("sound only", mp4([1] * 9, kind=b"soun"), "no picture"), ("in pieces", mp4([1] * 9, more=box(b"mvex")), "pieces"), ("empty", b"", "cut off")):
    check(f"{n}: said, no number", isinstance(says(b), str) and w in says(b), says(b))

even = [i / 30 for i in range(300)]
c = clocks({0: even}, 30); check("a time column computed from the frame number is recognized", c == {"back": [], "gaps": {}, "rate": {}, "made_up": True}, c)
r = random.Random(1); real = [i / 30 + r.uniform(-.004, .004) for i in range(300)]
c = clocks({0: real}, 30); check("a true clock that trembles: no fault, not computed", not c["back"] and not c["gaps"] and not c["rate"] and not c["made_up"], c)
c = clocks({0: real[:100] + [t + .5 for t in real[100:]]}, 30); check("half a second gone in it is found, at its frame", list(c["gaps"]) == [0] and c["gaps"][0][0][0] == 99 and len(c["gaps"][0]) == 1, c)
c = clocks({0: even[:50] + even[40:]}, 30); check("time that runs back", c["back"] == [0], c)
c = clocks({0: [i / 20 for i in range(300)]}, 30); check("another rate than stated", round(c["rate"][0]) == 20, c)
check("an episode of two frames, values that aren't numbers: no crash", clocks({0: [0, 1], 1: [0, float("nan"), 1, 2], 2: []}, 30)["gaps"] == {} and clocks({0: even}, 0)["rate"] == {})

rows = [(r.uniform(-1, 1), i / 100) for i in range(200)]; fig = lambda v: {"min": [min(c) for c in zip(*v)], "max": [max(c) for c in zip(*v)], "mean": [sum(c) / len(c) for c in zip(*v)]}
S = {0: {"action": fig(rows[:100])}, 1: {"action": fig(rows[100:])}}; E = [0] * 100 + [1] * 100; al = lambda v, s=S, e=E: altered(s, {"action": v}, e)
check("rows that fit their stored figures: silent", al(rows) == {"compared": 2, "episodes": {}}, al(rows))
x = al([*rows[:150], (rows[150][0], 9.0), *rows[151:]]); check("one changed number is found in its episode and joint", list(x["episodes"]) == [1] and "highest value of action 2" in x["episodes"][1] and "say 9" in x["episodes"][1], x)
check("a second cut out", list(al(rows[:40] + rows[70:], e=E[30:])["episodes"]) == [0]); check("another number of columns", "has 1 columns, its stored figures have 2" in al([q[:1] for q in rows])["episodes"][0])
check("no figures, or ones that aren't numbers: not compared, no crash", al(rows, {})["compared"] == 0 and al(rows, {0: {"action": {"min": None, "max": ["a"], "mean": [1]}}})["compared"] == 0 and al([(float("nan"), 1.0)] * 200)["compared"] == 0)
NEW = {"fps": 30, "total_episodes": 3, "total_frames": 300, "video_path": "videos/{video_key}/chunk-{chunk_index:03d}/file-{file_index:03d}.mp4", "features": {"top": {"dtype": "video"}, "action": {"dtype": "float32"}}}
OLD = {**NEW, "video_path": "videos/chunk-{episode_chunk:03d}/{video_key}/episode_{episode_index:06d}.mp4"}
came = {0: 100, 1: 100, 2: 100}; T, N = {e: even[:100] for e in came}, {e: list(range(100)) for e in came}
def put(p, b): p.parent.mkdir(parents=True, exist_ok=True); p.write_bytes(b) if isinstance(b, bytes) else p.write_text(b, encoding="utf-8")
with tempfile.TemporaryDirectory() as t:
    t = pathlib.Path(t); old = t / "old"
    put(old / "meta/episodes.jsonl", "".join(json.dumps({"episode_index": e, "length": 100}) + "\n" for e in came))
    put(old / "meta/episodes_stats.jsonl", "broken\n[1]\n" + "".join(json.dumps({"episode_index": e, "stats": {**S[e], "top": {"min": [0]}}}) + "\n" for e in S)); check("stored figures in the older layout", al(rows, figures(old)) == {"compared": 2, "episodes": {}})
    for e in came: put(old / f"videos/chunk-000/top/episode_{e:06d}.mp4", mp4([1] * 100))
    d = delivery(str(old), OLD, came, T, N); check("one video per episode, all agrees: silent", not faults(d) and not delivery_lines({"delivery": d}) and d["videos"] == 3, (faults(d), delivery_lines({"delivery": d})))
    put(old / "videos/chunk-000/top/episode_000001.mp4", mp4([1] * 130)); d = delivery(str(old), OLD, came, T, N)
    check("30 pictures too many are found in their episode", list(faults(d)) == [1] and "130 pictures for 100 frames" in faults(d)[1][0][1], faults(d))
    d = delivery(str(old), OLD, {0: 100, 1: 100}, T, N); check("an episode that isn't here is counted, not accused", d["absent"] == [2] and list(faults(d)) == [1])
    d = delivery(str(old), OLD, {**came, 2: 80, 3: 100}, T, N); F = faults(d); check("80 rows for 100 listed, and an episode nobody listed", F[2][0][0] == "list" and "isn't in" in F[3][0][1], F)
    d = delivery(str(old), OLD, {**came, 2: 80}, T, N, broken=1); check("with a damaged file the missing rows aren't blamed on the list", 2 not in faults(d))
    d = delivery(str(old), OLD, came, T, {**N, 0: [*range(50), *range(60, 110)]}); check("frame numbers that skip", "after row 49" in faults(d)[0][0][1], faults(d))
    put(old / "videos/chunk-000/top/episode_000001.mp4", mp4([1] * 95, scale=8)); d = delivery(str(old), OLD, came, T, N); check("5 pictures short and at another rate: both are said", d["videos_off"] and round(d["videos_rate"][0][1]) == 8, d)
    put(old / "videos/chunk-000/top/episode_000001.mp4", b"broken"); d = delivery(str(old), OLD, came, T, N); check("a broken video is named", d["videos_bad"] and "can't be read" in " ".join(delivery_lines({"delivery": d})))
    for w in ("../../{video_key}.mp4", "C:/x.mp4", "/etc/x", "{nothing}", 7, None, "{video_key.__class__}", "{file_index.x}", "{episode_index:9999999999d}", "{episode_index:{file_index}d}"):
        d = delivery(str(old), {**OLD, "video_path": w}, came, T, N); check(f"a video path of {w!r}: nothing outside the dataset is opened", d["videos"] == 0 and not d["videos_off"])
    d = delivery(str(t), {**OLD, "fps": "x", "total_episodes": None, "features": [1]}, came, {0: ["a", "b", "c", "d"]}, {0: ["a", "b"]}); check("a poor info file: no crash", not faults(d))
    try: import pyarrow as pa, pyarrow.parquet as pq
    except ImportError: pa = None; print("skipped: newer datasets (no pyarrow)")
    if pa:
        new = t / "new"; put(new / "videos/top/chunk-000/file-000.mp4", mp4([1] * 300))
        def lst(ends): (new / "meta/episodes").mkdir(parents=True, exist_ok=True); pq.write_table(pa.table({"episode_index": [0, 1, 2], "length": [100] * 3, "videos/top/chunk_index": [0] * 3, "videos/top/file_index": [0] * 3, "videos/top/from_timestamp": [0.0, *ends[:-1]], "videos/top/to_timestamp": ends}), new / "meta/episodes/file.parquet")
        lst([100 / 30, 200 / 30, 10.0]); d = delivery(str(new), NEW, came, T, N); check("several episodes in one video, all agrees: silent", not faults(d) and not delivery_lines({"delivery": d}) and d["videos"] == 1, d)
        lst([100 / 30, 211 / 30, 311 / 30]); d = delivery(str(new), NEW, came, T, N); check("a place in the video that is 11 pictures too long", sorted(faults(d)) == [1, 2] and "ends at 10.4 s" in faults(d)[2][0][1] and "111 pictures for 100" in faults(d)[1][0][1], faults(d))
        lst([100 / 30, 200 / 30, 10.0]); d = delivery(str(new), {**NEW, "total_episodes": 5}, came, T, N); put(new / "videos/top/chunk-000/file-000.mp4", mp4([1] * 500)); d = delivery(str(new), {**NEW, "total_episodes": 5}, came, T, N); check("part of the list is missing: the shared video isn't accused", not faults(d), faults(d))
        put(new / "videos/top/chunk-000/file-000.mp4", mp4([1] * 300)); lst([100 / 30, 200 / 30, 200 / 30 + .0]); t2 = pq.read_table(new / "meta/episodes/file.parquet")
        i = t2.schema.get_field_index("videos/top/from_timestamp"); j = t2.schema.get_field_index("videos/top/to_timestamp"); pq.write_table(t2.set_column(i, "videos/top/from_timestamp", pa.array([0.0, 0.0, 500.0])).set_column(j, "videos/top/to_timestamp", pa.array([100 / 30, 100 / 30, 500 + 100 / 30])), new / "meta/episodes/file.parquet")
        F = faults(delivery(str(new), NEW, came, T, N)); check("two episodes at one place, and one behind the end of the video", "also episode 0" in F[1][0][1] and "ends at 503.3 s" in F[2][0][1] and 0 not in F, F)
        pq.write_table(pa.table({"episode_index": [0, 1], **{f"stats/action/{w}": [S[e]["action"][w] for e in S] for w in ("min", "max", "mean")}}), new / "meta/episodes/file.parquet"); check("and in the newer one", al(rows, figures(new)) == {"compared": 2, "episodes": {}} and figures(t / "none") == {})
        lst([100 / 30, 211 / 30, 311 / 30]); put(new / "videos/top/chunk-000/file-000.mp4", mp4([1] * 320)); d = delivery(str(new), NEW, came, T, N); check("and the whole video against its episodes", d["videos_off"][0][1:3] == (320, 300), d["videos_off"])

R, crash, slow = random.Random(3), [], 0
base = [mp4([1] * 300), mp4([33, 34] * 100, 1000, front=True)]
for i in range(int(sys.argv[1]) if len(sys.argv) > 1 else 4000):
    b = bytearray(R.choice(base))
    for _ in range(R.randint(1, 6)): b[R.choice((R.randrange(len(b)), max(0, len(b) - R.randrange(1, 1500)), R.randrange(1500)))] = R.choice((0, 1, 255, R.randrange(256)))
    if R.random() < .2: b = b[: R.randrange(len(b))]
    s = time.perf_counter()
    try: read(bytes(b))
    except NotMp4: pass
    except Exception as e: crash.append(f"{type(e).__name__}: {e}")
    slow = max(slow, time.perf_counter() - s)
check(f"damaged videos: no crash; slowest {slow:.2f} s", not crash and slow < 1, crash[:3])
print("\ndelivery ok" if not bad else f"\n{bad} FAILED"); sys.exit(bool(bad))
