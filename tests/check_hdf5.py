"""HDF5 datasets (quaill/hdf5.py): the usual layouts, a damaged file, and the same answers as for LeRobot. Needs h5py. Run: python tests/check_hdf5.py"""
import math
import pathlib
import random
import sys
import tempfile

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
try:
    import h5py
except ImportError:
    local = pathlib.Path(__file__).resolve().parents[2] / "research/arms/h5lib"
    if not local.is_dir():
        print("hdf5 not checked: needs h5py")
        raise SystemExit(0)
    sys.path.insert(0, str(local))
    import h5py
from quaill.lerobot import check_dataset, is_dataset, render_dataset  # noqa: E402

bad = 0


def check(name, ok, saw=""):
    global bad
    bad += not ok
    print(("ok:   " if ok else "FAIL: ") + name + ("" if ok else f" ({saw})"))


r = random.Random(8)


def arm(n=400, joints=7):
    waves = [[(r.uniform(0.2, 0.6), r.uniform(0.02, 0.08), r.uniform(0, 6.3)) for _ in range(3)] for _ in range(joints)]
    return [[sum(a * math.sin(w * t + p) for a, w, p in j) + r.gauss(0, 0.0005) for j in waves] for t in range(n)]


def command(v):
    return [[x + 0.01 * math.sin(i) for x in p] for i, p in enumerate(v)]


with tempfile.TemporaryDirectory() as t:
    t = pathlib.Path(t)
    runs = [arm() for _ in range(12)]

    def aloha(d, runs):  # one file per episode, observations/qpos
        d.mkdir()
        for i, v in enumerate(runs):
            with h5py.File(d / f"episode_{i}.hdf5", "w") as h:
                h["action"], h["observations/qpos"], h["observations/qvel"] = command(v), v, v
                h["observations/images/top"] = [[0] * 4] * len(v)
        return check_dataset(str(d))

    d = aloha(t / "a", runs)
    check("one file per episode: the right columns, in the files' order", d.get("columns") == (["action"], ["observations/qpos"]) and d["names"][10] == "episode_10.hdf5" and d["episode_count"] == 12, d.get("columns") or d)
    check("nothing missing, and no made-up frame rate", d["missing_time"]["answer"] == "none found" and "don't state a frame rate" in render_dataset(d) and " min" not in render_dataset(d).split("\n")[0], d["missing_time"])
    d = aloha(t / "lost", [[x for x in v if r.random() > 0.06] for v in runs])
    check("lost frames are found", d["missing_time"]["answer"] == "missing", d["missing_time"])
    old = aloha(t / "old", [[v[(i * 6 // 10) * 10 // 6] for i in range(len(v))] for v in runs])
    check("an arm read too seldom is said without a frame rate too", "less often than the frames were stored" in render_dataset(old), render_dataset(old))
    d = t / "one"
    d.mkdir()
    with h5py.File(d / "demo.hdf5", "w") as h:  # all episodes in one file, joints and gripper apart, and things that aren't measured positions
        for i, v in enumerate(runs):
            g = h.create_group(f"data/demo_{i}")
            g["actions"], g["obs/robot0_joint_pos"], g["obs/robot0_gripper_qpos"] = command(v), v, [[x[0] / 9] for x in v]
            g["obs/robot0_joint_pos_cos"], g["obs/robot0_joint_vel"], g["next_obs/robot0_joint_pos"], g["joint_pos_target"], g["obs/object"] = v, v, v, v, v
            g["obs/joint_pos_of_something_shorter"] = v[:9]
        h["data"].attrs["control_freq"] = 20
        h["mask/train"] = [b"demo_0"]
    x = check_dataset(str(d))
    check("one file with all episodes: measured joints only, in number order, with the frame rate it states", x.get("columns") == (["actions"], ["obs/robot0_gripper_qpos", "obs/robot0_joint_pos"]) and x["fps"] == 20 and x["names"][10] == "demo.hdf5:data/demo_10", (x.get("columns"), x.get("fps"), x.get("names")))
    check("the file itself works too, not only its folder", is_dataset(str(d / "demo.hdf5")) and check_dataset(str(d / "demo.hdf5"))["sha256"] == x["sha256"])
    d = t / "groups"
    d.mkdir()
    for i, v in enumerate(runs[:4]):
        with h5py.File(d / f"{i}.h5", "w") as h:  # the commands are a group too, one table per arm; the command is the position itself
            for part in ("action", "state"):
                h[f"{part}/left_arm_joint_states"], h[f"{part}/left_ee_poses"], h[f"{part}/right_arm_joint_states"] = v, v, v
            h["info/frequency"] = 25
    x = check_dataset(str(d))
    check("commands in a group: joints with joints, and they say nothing new", x["columns"] == (["action/left_arm_joint_states", "action/right_arm_joint_states"], ["state/left_arm_joint_states", "state/right_arm_joint_states"]) and x["fps"] == 25 and x["nothing_new"] == [0, 1, 2, 3], (x.get("columns"), x.get("fps"), x.get("nothing_new")))
    (d / "4.h5").write_bytes((d / "3.h5").read_bytes()[:3000])
    x = check_dataset(str(d))
    check("a cut-off file is said, the others are answered", x["episode_count"] == 4 and len(x["damaged_files"]) == 1 and "damaged" in render_dataset(x), x["damaged_files"])
    with h5py.File(d / "3.h5", "a") as h:
        h["info/frequency"][()] = 50
    x = check_dataset(str(d))
    check("files that state different rates: said, and not called unstated", x["fps"] == 0 and x["rates"] == [25, 25, 25, 50] and "different frame rates (25, 50)" in render_dataset(x), x.get("rates"))
    with h5py.File(d / "4.h5", "w") as h:
        h["note"] = [1.0]
    x = check_dataset(str(d))
    check("a file without an episode is counted and said", x["episode_count"] == 4 and x["without"] == 1 and "hold no episode" in render_dataset(x), x.get("without"))
    with h5py.File(d / "5.h5", "w") as h:
        h["action"], h["qpos"] = [[1.0, 2.0]] * 50, [[1.0, 2.0]] * 50
    check("another robot in the same folder: an error that says so", "different numbers" in check_dataset(str(d)).get("error", ""))
    with h5py.File(t / "x.h5", "w") as h:
        h["weights"] = [[1.0]]
        h["gone"] = h5py.ExternalLink("nowhere.h5", "/a")
        h["action"] = h5py.SoftLink("/nothing")
    check("a file without episodes, with dead links: an error, no crash", "error" in check_dataset(str(t / "x.h5")), check_dataset(str(t / "x.h5")))
    check("a folder without any is no dataset", not is_dataset(str(pathlib.Path(__file__).parent)))
print("\nhdf5 ok" if not bad else f"\n{bad} FAILED")
sys.exit(bool(bad))
