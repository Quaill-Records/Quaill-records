"""Arms: a person's commands sit on a device's steps, software's don't. Run: python tests/check_armgrid.py"""
import json
import math
import pathlib
import random
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from quaill.checks.armgrid import person_moved
from quaill.lerobot import check_dataset, disagreeing, explained, render_dataset

bad = 0


def say(ok, text):
    global bad
    bad += not ok
    print("ok:" if ok else "FAIL:", text)


def arm(seed, n, person, step=360 / 4095, round_to=None, levels=None, noise=0.0, scale=(1.0,) * 6):
    """n commands for six joints; person(i): is frame i a person's?"""
    r = random.Random(seed)
    f = [[(r.uniform(5, 25), r.uniform(0.002, 0.03), r.uniform(0, 6)) for _ in range(4)] for _ in range(6)]
    out = []
    for i in range(n):
        row = []
        for j in range(6):
            v = sum(a * math.sin(w * i + p) for a, w, p in f[j]) + (0.0 if person(i) else r.gauss(0, 0.05))
            if person(i):
                v = round(v / step) * step + (r.gauss(0, noise) if noise else 0.0)
            elif levels:
                v = round(v / (180 / levels)) * (180 / levels)
            row.append((round(v, round_to) if round_to is not None else v) * scale[j])
        out.append(tuple(row))
    return out


N = 6000
turns = lambda i: i // 500 % 4 == 1
for name, kw in (("degrees", {}), ("each joint calibrated differently", {"scale": (0.01137, 0.0123, 0.0098, 0.0131, 0.0105, 0.0117)}), ("radians", {"scale": (math.pi / 180,) * 6}), ("a SpaceMouse", {"step": 100 / 350, "scale": (0.01,) * 6}), ("16-bit motors", {"step": 25 / 65535 * 200, "scale": (1 / 200,) * 6})):
    a = arm(1, N, turns, **kw)
    hit = person_moved(a)
    got = sum(w for i, w in enumerate(hit[0]) if turns(i)) / sum(map(turns, range(N))) if hit else 0
    wrong = sum(w for i, w in enumerate(hit[0]) if not turns(i) and not turns(i - 3) and not turns(i + 3)) if hit else -1
    say(got > 0.9 and wrong == 0, f"{name}: {100 * got:.0f}% of the person's frames found, {wrong} of the software's")
for name, kw in (("free decimals", {}), ("rounded to 0.001", {"round_to": 3}), ("rounded to 0.1", {"round_to": 1}), ("rounded to 0.1 degree, then radians", {"round_to": 1, "scale": (math.pi / 180,) * 6}), ("256 levels, as some models send", {"levels": 256}), ("1024 levels", {"levels": 1024})):
    wrong = sum(bool((h := person_moved(arm(s, N, lambda i: False, **kw))) and any(h[0])) for s in range(6))
    say(wrong == 0, f"HONEST software only, {name}: called a person in {wrong}/6")
import struct

half = lambda x: struct.unpack("e", struct.pack("e", x))[0]  # a model's number in 16 bits
brain = lambda x: struct.unpack("f", b"\0\0" + struct.pack("f", x)[2:])[0]  # the other 16-bit kind
for name, short in (("16-bit decimals", half), ("bfloat16", brain)):
    wrong = 0
    for s in range(12):
        r = random.Random(s)
        size = [(r.uniform(0.2, 3), r.uniform(-1, 1)) for _ in range(6)]  # what the model's -1..1 means for each joint
        wrong += bool((h := person_moved([tuple(short(x / 60) * k + m for x, (k, m) in zip(row, size)) for row in arm(s, N, lambda i: False)])) and any(h[0]))
    say(wrong == 0, f"HONEST software only, a model that computes in {name}: called a person in {wrong}/12")
wrong = 0
for s in range(8):  # joints that hardly move, far from zero: only the last digits of the stored number change
    r = random.Random(s)
    wrong += bool((h := person_moved([tuple(struct.unpack("f", struct.pack("f", 150 + 20 * j + 0.15 * math.sin(0.01 * i * (j + 1)) + r.gauss(0, 0.0005)))[0] for j in range(6)) for i in range(N)])) and any(h[0]))
say(wrong == 0, f"HONEST software only, joints that hardly move: called a person in {wrong}/8")
print(f"known miss: noise of a tenth of a step on a person's commands: {'found' if person_moved(arm(1, N, turns, noise=0.009)) else 'not found'}")

local = pathlib.Path(__file__).resolve().parents[2] / "research/arms/lib"
if local.is_dir():  # not installed here, but at hand
    sys.path.append(str(local))
try:
    import pyarrow as pa
    import pyarrow.parquet as pq
except ImportError:
    print("skipped: datasets (no pyarrow)")
else:
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as d:
        d = pathlib.Path(d)
        (d / "meta").mkdir()
        (d / "data" / "chunk-000").mkdir(parents=True)
        (d / "meta" / "info.json").write_text(json.dumps({"fps": 30}))
        a = arm(3, N, turns)
        label = [turns(i) and i < 4000 for i in range(N)]  # the last turn of the person is not labeled
        pq.write_table(pa.table({"action": pa.array([list(x) for x in a], pa.list_(pa.float32())), "episode_index": [i // 500 for i in range(N)], "intervention": [[x] for x in label]}), d / "data" / "chunk-000" / "file-000.parquet")
        (d / "data" / "chunk-000" / "file-001.parquet").write_bytes(b"PAR1 cut off")
        r = check_dataset(str(d))
        t = render_dataset(r)
        say(r["can_tell"] and [x["episode"] for x in disagreeing(r)] == [9] and "in 1 episode(s)" in t, "a dataset: the one episode whose label hides a person is named")
        pq.write_table(pa.table({"action": pa.array([list(x) for x in arm(5, 3000, lambda i: False)], pa.list_(pa.float32())), "episode_index": [0] * 3000}), d / "data" / "chunk-000" / "file-000.parquet")
        say(render_dataset(check_dataset(str(d))).count("CAN'T TELL") == 1, "software only: can't tell, not 'nobody'")
        own = [tuple(round(x / (360 / 4095)) * (360 / 4095) for x in row) for row in arm(6, 3000, lambda i: False)]
        for lag in (0, 1, 3):
            late = [list(own[max(0, i - lag)]) for i in range(3000)]
            pq.write_table(pa.table({"action": pa.array([list(x) for x in own], pa.list_(pa.float32())), "observation.state": pa.array(late, pa.list_(pa.float32())), "episode_index": [0] * 3000}), d / "data" / "chunk-000" / "file-000.parquet")
            say(("SAY NOTHING NEW" in render_dataset(check_dataset(str(d)))) == (lag == 0), f"commands {lag} frame(s) ahead of the arm: {'they say nothing new' if not lag else 'they do say where to go'}")
            say("measured positions" in render_dataset(check_dataset(str(d))), f"HONEST software, actions are the arm's own sensors {lag} frame(s) ahead: can't tell")
        for says, want in ((["human" if turns(i) else "act_v2" for i in range(N)], 1), (["act_v2"] * N, 0)):
            pq.write_table(pa.table({"action": pa.array([list(x) for x in a], pa.list_(pa.float32())), "episode_index": [i // 500 for i in range(N)], "intervention": label, "complementary_info.collector_policy_id": says}), d / "data" / "chunk-000" / "file-000.parquet")
            x = check_dataset(str(d))
            say(len(disagreeing(x)) == 1 and len(explained(x)) == want and ("another column" in render_dataset(x)) == bool(want), f"the hidden person is {'named in another column, and that is said' if want else 'named nowhere, and nothing is claimed'}")
        d2 = d / "split"
        (d2 / "meta").mkdir(parents=True)
        (d2 / "data").mkdir()
        (d2 / "meta" / "info.json").write_text(json.dumps({"fps": 30}))
        f32 = lambda rows, n: pa.array(rows, pa.list_(pa.float32(), n))
        half = {"left_arm": f32([list(x[:3]) for x in own], 3), "right_arm": f32([list(x[3:]) for x in own], len(own[0]) - 3)}
        pq.write_table(pa.table({**{"action." + k: v for k, v in half.items()}, **{"observation.state." + k: v for k, v in half.items()}, "action.gripper_pose": f32([[1.0] * 6] * 3000, 6), "observation.state.camera_valid": pa.array([1] * 3000, pa.int8()), "episode_index": [i // 500 for i in range(3000)]}), d2 / "data" / "file-000.parquet")
        x = check_dataset(str(d2))
        say(x.get("columns") == (["action.left_arm", "action.right_arm"], ["observation.state.left_arm", "observation.state.right_arm"]) and not x["damaged_files"] and len(x["nothing_new"]) == 6, f"each arm in a column of its own: both are read ({x.get('error') or x.get('columns')})")
        rnd = random.Random(12)
        free = [[math.sin(i * w) + rnd.gauss(0, 0.001) for w in (0.011, 0.017, 0.023, 0.03, 0.041, 0.05, 0.06)] for i in range(3000)]
        legs = [[2 * x for x in row] for row in own]  # the robot's own sensors count in steps
        cols = {"action.arm": f32(free, 7), "observation.state.arm": f32([[x + rnd.gauss(0, 0.01) for x in row] for row in free], 7), "action.legs": f32(legs, len(own[0])), "observation.state.legs": f32(legs, len(own[0]))}
        pq.write_table(pa.table({**cols, "episode_index": [i // 500 for i in range(3000)]}), d2 / "data" / "file-000.parquet")
        x = check_dataset(str(d2))
        say(not x["can_tell"] and x["copied_columns"] == list(range(7, 7 + len(own[0]))) and "left out" in render_dataset(x), f"HONEST software moves the arms, the legs' own sensors are stored as commands: no person ({x['copied_columns']}, {x['can_tell']})")
        lost = [x for i, x in enumerate([[sum(math.sin(i * w * (j + 2) / 5 + j + k) for k, w in enumerate((0.03, 0.05, 0.08))) for j in range(6)] for i in range(4000)]) if i % 4 != 3]
        hand = [x + [rnd.gauss(0, 0.3) for _ in range(6)] for x in lost]  # the hand's position, worked out, with noise of its own
        pq.write_table(pa.table({"action": f32([[rnd.random()] * 12 for _ in hand], 12), "observation.state": f32(hand, 12), "episode_index": [i // 500 for i in range(3000)]}), d2 / "data" / "file-000.parquet")
        found = []
        for hand_name in ("eef_pos_x_m", "sensor"):
            (d2 / "meta" / "info.json").write_text(json.dumps({"fps": 30, "features": {"observation.state": {"names": [f"arm_joint_{j}_rad" for j in range(6)] + [f"{hand_name}_{j}" for j in range(6)]}}}))
            found.append(check_dataset(str(d2))["missing_time"]["answer"])
        say(found[0] == "missing" and found[1] != "missing", f"the hand's computed position no longer hides lost frames ({found})")
        (d2 / "meta" / "info.json").write_text(json.dumps({"fps": 30}))
        arm = [tuple(v) for v in own]
        aim = [arm[min(i + 4, 2999)] for i in range(3000)]  # commands that lead the arm

        def ask(a, s, e=None, name="file-000.parquet"):
            pq.write_table(pa.table({"action": pa.array([list(x) for x in a], pa.list_(pa.float64())), "observation.state": pa.array([list(x) for x in s], pa.list_(pa.float64())), "episode_index": e or [i // 500 for i in range(len(a))]}), d2 / "data" / name)
            return check_dataset(str(d2))
        plain = ask(aim, arm)
        for what, bad_value in (("NaN", math.nan), ("infinite", math.inf), ("empty", None)):
            for where in ("command", "position"):
                rows = list(aim if where == "command" else arm)
                rows[700] = (bad_value, *rows[700][1:])
                x = ask(rows, arm) if where == "command" else ask(aim, rows)
                say(x.get("not_numbers") == 1 and not x["damaged_files"] and x["can_tell"] == plain["can_tell"] and "isn't a number" in render_dataset(x), f"one {what} value in a {where}: said, and the rest is still checked ({x.get('error') or x['not_numbers']})")
                say(x.get("holes") == {1: 1}, f"and in which episode ({x.get('holes')})")
        x = ask(aim, [(math.nan, *v[1:]) if i < 1600 else v for i, v in enumerate(arm)])
        say(x["holes"] == {0: 500, 1: 500, 2: 500, 3: 100}, f"a column that has no number in more than half of the frames is left out, and still said ({x['holes']})")
        x = ask(aim, [(math.nan, *arm[0][1:]), *arm[1:]])
        say(x["missing_time"] is not None and x["missing_time"]["answer"] == plain["missing_time"]["answer"] and x["mixed"] == plain["mixed"], "one bad value in the very first frame doesn't stop the other checks")
        own_way = [tuple(v + rnd.gauss(0, 0.01) for v in p) for p in arm]
        say(not ask(own_way, [*arm[:700], (math.nan, *arm[700][1:]), *arm[701:]]).get("error"), "nor does one in data without a device's steps end the program")
        turn = sorted(range(3000), key=lambda i: (i % 500, i // 500))  # every episode's first row, then every second one
        twice = lambda v: [v[i % 500] if i >= 2500 else v[i] for i in range(3000)]  # noqa: E731  the last episode is the first again
        a, s = twice(aim), twice(arm)
        x, y = ask(a, s), ask([a[i] for i in turn], [s[i] for i in turn], [i // 500 for i in turn])
        say(x["repeated"] == y["repeated"] == [[0, 5]] and x["missing_time"] == y["missing_time"] and x["episodes"] == y["episodes"], f"rows of the episodes in turn, not one after the other: the same answer ({y['repeated']})")
        x = ask(aim, [(*v, math.nan) for v in arm])
        say(not x.get("error") and x["can_tell"] == plain["can_tell"], "a column that is never a number is left out")
        tiny = [tuple(v + rnd.gauss(0, 1e-7) for v in p) for p in arm]
        say(len(ask(tiny, arm)["nothing_new"]) == 6 and not ask(aim, arm)["nothing_new"], "commands that are the position plus noise in the last digits still say nothing new")
        say(len(ask([(*v[:-1], math.sin(i / 40)) for i, v in enumerate(arm)], arm)["nothing_new"]) == 6, "one gripper with a command of its own doesn't hide it")
        ask(aim, arm)
        x = ask([(*v, 0.5) for v in aim], arm, name="file-001.parquet")
        say("different numbers" in x.get("error", ""), f"files with different columns: said ({x.get('error')})")
        (d2 / "data" / "file-001.parquet").unlink()
        (d2 / "meta" / "info.json").write_text('{"fps": NaN}')
        say(ask(aim, arm)["fps"] == 0, "a frame rate that isn't a number is none")
        import struct
        half = lambda v: struct.unpack("e", struct.pack("e", v))[0]  # noqa: E731
        soft = [tuple(half(0.95 * math.sin(i * w / 9 + w * 40)) for w in (0.11, 0.17, 0.23, 0.3, 0.41, 0.5)) for i in range(3000)]
        say(not ask(soft, [()] * 3000)["can_tell"], "HONEST software stored in 16 bits isn't a person")
        pq.write_table(pa.table({"reward": [1.0] * 9, "episode_index": [0] * 9}), d2 / "data" / "file-000.parquet")
        say("no column with commands" in check_dataset(str(d2)).get("error", ""), "a dataset without commands: said, and not called damaged")
        say(len(r["damaged_files"]) == 1 and "damaged" in t, "a cut-off file is said, not hidden")
print("ok: armgrid" if not bad else f"{bad} FAILED")
raise SystemExit(bool(bad))
