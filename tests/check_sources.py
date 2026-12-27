"""Which programs were connected to the robot's controls: what the node writes (with a stand-in for ROS, so the real ROS calls
are not tested here) and what the checker reads. Run: python tests/check_sources.py"""
import json
import sys
import types
from pathlib import Path
from types import SimpleNamespace as N

HERE = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(HERE), str(HERE / "ros2_ws/src/quaill_recorder")]
from quaill.checks.sources import SOURCES_TOPIC, check_sources  # noqa: E402
from quaill_recorder.sources import Sources, is_command, program  # noqa: E402

S = 10**9
bad = 0


def check(name, ok, saw=""):
    global bad
    bad += not ok
    print(("ok:   " if ok else "FAIL: ") + name + ("" if ok else f" ({saw})"))


class M:
    def __init__(self, topic, t, body):
        self.topic, self.t, self._b = topic, t, body

    def body(self):
        return self._b


def robot(plan, end=60, look=0.5, dead=(), lone=()):
    """plan: (program, topic, from, to) in seconds; dead: stretches in which the node doesn't run; lone: messages nobody is listed for"""
    src, msgs = Sources(5.0), []
    for i in range(int(end / look)):
        t = i * look
        if any(a <= t < b for a, b in dead):
            continue
        topics = {}
        for p, topic, a, b in plan:
            if a <= t < b:
                topics.setdefault(topic, ("geometry_msgs/msg/Twist", []))[1].append(p)
        line = src.line(int(t * S), topics)
        if line:
            msgs.append(M(SOURCES_TOPIC, int(t * S), {"data": line}))
    for p, topic, a, b in [*plan, *[("", t, a, b) for t, a, b in lone]]:
        msgs += [M(topic, int((a + k * 0.1) * S), None) for k in range(int((b - a) * 10))]
    log = N(messages=sorted(msgs, key=lambda m: m.t), start=0, end=end * S)
    return check_sources(log, lambda m: m.t)


codes = lambda r: [f.code for f in r.findings]
r = robot([("/nav", "/cmd_vel", 0, 60)])
check("one program all the way", [(p.name, p.cuts) for p in r.programs] == [("/nav", [(0, 60 * S)])] and codes(r) == ["SOURCE"], (r.programs, codes(r)))
r = robot([("/nav", "/cmd_vel", 0, 60), ("/bridge", "/cmd_vel", 20, 31)])
came = r.came(0)
check("a second one that connects for 11 s is named with its time", [(p.name, round(t / S)) for t, p in came] == [("/bridge", 20)] and abs(came[0][1].cuts[0][1] - 31 * S) <= S, r.programs)
r = robot([("/nav", "/cmd_vel", 0, 60), ("/bridge", "/cmd_vel", 20, 21), ("/bridge", "/cmd_vel", 40, 41)])
check("one that comes twice is one program with two times", [len(p.cuts) for p in r.programs if p.name == "/bridge"] == [2], r.programs)
r = robot([("/nav", "/cmd_vel", 0, 60)], dead=[(25, 50)])
check("time in which the node was off is said, not filled in", "SOURCES_GAP" in codes(r) and len(r.unwatched) == 1 and r.unwatched[0][0] == 20 * S and r.unwatched[0][1] == 50 * S, r.unwatched)
r = robot([("/nav", "/cmd_vel", 0, 60)], dead=[(0, 30)])
check("a node that starts late: the time before is not watched", r.unwatched == [(0, 30 * S)] and not r.came(0), (r.unwatched, r.came(0)))
r = robot([("/nav", "/cmd_vel", 0, 60)], dead=[(20, 60)])
check("a node that stops early: the time after is not watched", len(r.unwatched) == 1 and r.unwatched[0][1] == 60 * S, r.unwatched)
r = robot([("/nav", "/cmd_vel", 0, 20)], lone=[("/cmd_vel", 30, 40)])
check("commands from nobody on the list are reported", "SOURCE_UNSEEN" in codes(r), codes(r))
r = robot([("/nav", "/cmd_vel", 0, 20), ("/nav", "/cmd_vel", 40, 60)])
check("a program that restarts is no contradiction", "SOURCE_UNSEEN" not in codes(r), codes(r))
r = robot([])
check("nothing connected", r.present and not r.programs and not r.unwatched, r)
r = check_sources(N(messages=[M("/cmd_vel", 1, None)], start=0, end=S), lambda m: m.t)
check("a log without the list says nothing", not r.present and not r.findings)
r = check_sources(N(messages=[M(SOURCES_TOPIC, 1, {"data": "{not json"}), M(SOURCES_TOPIC, 2, None), M(SOURCES_TOPIC, 3, {"data": '{"every_s": 5, "topics": {"/a": {"from": 3}}}'})], start=0, end=S), lambda m: m.t)
check("broken lists don't stop the check", codes(r) == ["SOURCES_UNREADABLE"], codes(r))
s = Sources(5.0)
said = [bool(s.line(int(t * S), {"/cmd_vel": ("x/Twist", ["/a"])})) for t in (0, 1, 4.9, 5.0, 6)]
check("the node repeats itself every 5 s and is quiet in between", said == [True, False, False, True, False], said)
check("types that can command a robot", is_command("geometry_msgs/msg/Twist") and is_command("trajectory_msgs/msg/JointTrajectory") and not is_command("sensor_msgs/msg/Image"))
check("names", program("nav", "/", b"") == "/nav" and program("nav", "/robot1", b"") == "/robot1/nav" and program("_NODE_NAME_UNKNOWN_", "/", bytes([1, 171])) == "unnamed 01ab")

# the node itself, with stand-ins for the ROS modules
sent = []
graph = {"/cmd_vel": (["geometry_msgs/msg/Twist"], [N(node_name="nav", node_namespace="/", endpoint_gid=[1])]), "/scan": (["sensor_msgs/msg/LaserScan"], []), "/quaill/x": (["geometry_msgs/msg/Twist"], [])}


class Node:
    def __init__(self, name):
        self.values, self.now = {}, 0

    def declare_parameter(self, k, v):
        self.values[k] = v

    get_parameter = lambda self, k: N(value=self.values[k])
    create_publisher = lambda self, *a: N(publish=lambda m: sent.append(m.data))
    create_timer = lambda self, *a: None
    get_clock = lambda self: N(now=lambda: N(nanoseconds=self.now))
    get_topic_names_and_types = lambda self: [(t, k) for t, (k, _) in graph.items()]
    get_publishers_info_by_topic = lambda self, t: graph[t][1]


any_ = type("Any", (), {"__getattr__": lambda s, n: n, "__call__": lambda s, **k: None})()
for name, what in {"rclpy": {}, "rclpy.executors": {"ExternalShutdownException": Exception}, "rclpy.node": {"Node": Node}, "rclpy.qos": dict.fromkeys(("DurabilityPolicy", "HistoryPolicy", "QoSProfile", "ReliabilityPolicy"), any_), "std_msgs": {}, "std_msgs.msg": {"String": lambda data: N(data=data)}}.items():
    sys.modules[name] = types.ModuleType(name)
    sys.modules[name].__dict__.update(what)
from quaill_recorder.sources_node import SourcesNode  # noqa: E402

n = SourcesNode()
n.look()
graph["/cmd_vel"][1].append(N(node_name="phone", node_namespace="/", endpoint_gid=[2]))
n.now = S
n.look()
n.look()
check("the node writes the list, and again when a program connects", [json.loads(x)["topics"]["/cmd_vel"]["from"] for x in sent] == [["/nav"], ["/nav", "/phone"]] and "/scan" not in sent[0] and "/quaill/x" not in sent[0], sent)
# a whole log file, through the checker
import tempfile  # noqa: E402

from mcap.writer import Writer  # noqa: E402
from quaill.engine import run  # noqa: E402
from quaill.plain import facts  # noqa: E402
from quaill.report import render_drove  # noqa: E402

T0 = 1_790_000_000 * S
with tempfile.TemporaryDirectory() as tmp:
    f = str(Path(tmp) / "a.mcap")
    with open(f, "wb") as out:
        w = Writer(out)
        w.start()
        ch = {t: w.register_channel(topic=t, message_encoding="json", schema_id=w.register_schema(name=k, encoding="jsonschema", data=b"{}")) for t, k in (("/cmd_vel", "geometry_msgs/msg/Twist"), (SOURCES_TOPIC, "std_msgs/msg/String"))}
        src = Sources(5.0)
        for i in range(600):
            t = T0 + i * S // 10
            v = {"linear": {"x": 0.3 + 0.0137 * (i % 7), "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": 0.01 * (i % 5)}}
            w.add_message(channel_id=ch["/cmd_vel"], log_time=t, publish_time=t, sequence=i, data=json.dumps(v).encode())
            line = src.line(t, {"/cmd_vel": ("geometry_msgs/msg/Twist", ["/nav"] + ["/vr_bridge"] * (200 <= i < 300))})
            if line:
                w.add_message(channel_id=ch[SOURCES_TOPIC], log_time=t, publish_time=t, sequence=i, data=json.dumps({"data": line}).encode())
        w.finish()
    rep = run(f, "none", "")
    row = [r for r in facts(rep)["rows"] if r[0].startswith("Which programs")]
    check("in a log file: the plain answer names both and when the second came", row and row[0][1] == "2 connected" and "/vr_bridge connected at 00:20" in row[0][2], row)
    check("and so does quaill drove", "/vr_bridge connected to /cmd_vel at 00:20" in render_drove(rep), render_drove(rep))
print("\nsources ok" if not bad else f"\n{bad} FAILED")
raise SystemExit(1 if bad else 0)
