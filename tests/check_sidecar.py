"""The recorder's own logic, run with stand-ins for ROS: what it does with odd names, late publishers, a slow timestamp authority,
a full disk, a crash and a mode that nobody knows. The real ROS calls are not tested here. Run: python tests/check_sidecar.py"""
import json
import os
import sys
import tempfile
import time
import types
from pathlib import Path
from types import SimpleNamespace as N

HERE = Path(sys.argv[1] if len(sys.argv) > 1 else Path(__file__).resolve().parent.parent)
sys.path[:0] = [str(HERE / "ros2_ws/src/quaill_recorder"), str(HERE / "ros2_ws/src/quaill_demo_robot")]
bad = 0


def check(name, ok, saw=""):
    global bad
    bad += not ok
    print(("ok:   " if ok else "FAIL: ") + name + ("" if ok else f" ({str(saw)[:300]})"))


class QoS:
    def __init__(self, history=None, depth=10, reliability="reliable", durability="volatile"):
        self.reliability, self.durability = reliability, durability


def heard(offer, want):
    """ROS connects a listener only to a publisher that offers at least what it asks for"""
    return not (want.reliability == "reliable" and offer.reliability == "best effort" or want.durability == "latched" and offer.durability == "volatile")


graph, given, logged, remap = {}, {}, [], {}  # topic -> [type, publishers' offers]


class Log:
    def _say(self, text, **_):
        logged.append(text)

    info = warning = error = _say


class Node:
    executor = N(spin_once=lambda timeout_sec=0: None)

    def __init__(self, name):
        self.values, self.subs, self.sent, self.timers, self.now = {"use_sim_time": given.get("use_sim_time", False)}, {}, {}, [], given.get("now", 5 * 10**18)

    def declare_parameter(self, k, v):
        self.values[k] = given.get(k, v)

    get_parameter = lambda self, k: N(value=self.values[k])
    get_clock = lambda self: N(now=lambda: N(nanoseconds=self.now, to_msg=lambda: self.now))
    get_logger = lambda self: Log()
    resolve_topic_name = lambda self, t: remap.get("/" + t.lstrip("/"), "/" + t.lstrip("/"))
    get_topic_names_and_types = lambda self: [(t, [k]) for t, (k, _) in graph.items()]
    get_publishers_info_by_topic = lambda self, t: [N(qos_profile=q) for q in graph[t][1]]

    count_publishers = lambda self, t: len(graph[t][1]) if t in graph else 0

    def create_publisher(self, kind, topic, qos):
        self.sent[topic] = []
        graph.setdefault(topic, [kind.ros, []])[1].append(qos if isinstance(qos, QoS) else QoS())
        return N(topic_name=topic, publish=self.sent[topic].append)

    def create_subscription(self, kind, topic, call, qos, raw=False):
        s = N(call=call, qos=qos, topic=topic)
        self.subs.setdefault(topic, []).append(s)
        return s

    def destroy_subscription(self, s):
        self.subs[s.topic].remove(s)

    def create_timer(self, s, call, clock=None):
        self.timers.append(N(every=s, call=call, clock=clock))

    destroy_node = lambda self: None

    def deliver(self, topic, offer, data):
        for s in self.subs.get(topic, []):
            if heard(offer, s.qos):
                s.call(data)


def message(ros):
    return type("Msg", (), {"ros": ros, "__init__": lambda self, **k: self.__dict__.update(k)})


class Down(Exception):
    pass


def module(name, **what):
    sys.modules[name] = types.ModuleType(name)
    sys.modules[name].__dict__.update(what)


state = N(steps=[])


class Executor:
    def add_node(self, n):
        n.executor, state.node = self, n

    def spin_once(self, timeout_sec=0):
        if state.steps:
            state.steps.pop(0)(state.node)
        else:
            state.ok = False

    shutdown = lambda self: None


def spin(node):
    raise Down


module("rclpy", init=lambda **k: None, ok=lambda: state.ok, shutdown=lambda: None, spin=spin)
module("rclpy.clock", Clock=lambda clock_type=None: clock_type, ClockType=N(STEADY_TIME="steady"))
module("rclpy.executors", ExternalShutdownException=Down, SingleThreadedExecutor=Executor)
module("rclpy.node", Node=Node)
module("rclpy.signals", SignalHandlerOptions=N(NO=0))
module("rclpy.qos", QoSProfile=QoS, HistoryPolicy=N(KEEP_LAST=0), ReliabilityPolicy=N(RELIABLE="reliable", BEST_EFFORT="best effort"), DurabilityPolicy=N(VOLATILE="volatile", TRANSIENT_LOCAL="latched"))
module("rosidl_runtime_py")
module("rosidl_runtime_py.utilities", get_message=lambda t: t)
LINK = "quaill_msgs/msg/ChainLink"
module("quaill_msgs")
module("quaill_msgs.msg", ChainLink=message(LINK), SessionEvent=message("quaill_msgs/msg/SessionEvent"), ControlModeReport=message("quaill_msgs/msg/ControlModeReport"))
module("std_msgs")
module("std_msgs.msg", String=message("std_msgs/msg/String"))
module("geometry_msgs")
module("geometry_msgs.msg", Twist=message("geometry_msgs/msg/Twist"))
module("autoware_adapi_v1_msgs")
module("autoware_adapi_v1_msgs.msg", OperationModeState=message("autoware_adapi_v1_msgs/msg/OperationModeState"))
from quaill_demo_robot import mode_manager  # noqa: E402
from quaill_recorder import chain_node, control_mode_node  # noqa: E402

chain_node.MARKER_WAIT_S = 0.05
TWIST = "geometry_msgs/msg/Twist"
strict, loose, latched = QoS(), QoS(reliability="best effort"), QoS(durability="latched")
work = tempfile.TemporaryDirectory(ignore_cleanup_errors=True)
count = 0


def chain(topics, now_there, folder=None, **params):
    global count
    count += 1
    graph.clear()
    graph.update({t: [k, list(p)] for t, (k, p) in now_there.items()})
    logged.clear()
    given.clear()
    given.update({"topics": topics, "sign": False, "state_dir": folder or str(Path(work.name) / str(count)), **params})
    return chain_node.ChainNode()


links = lambda n, topic=None: [m for m in n.sent["/quaill/chain"] if topic in (None, m.topic)]
events = lambda n: [m.event for m in n.sent["/quaill/session"]]
look = lambda n: n._discover_and_subscribe()

# names
n = chain(["cmd_vel"], {"/cmd_vel": (TWIST, [strict])})
n.deliver("/cmd_vel", strict, b"1234")
check("a topic given without its slash is chained", len(links(n, "/cmd_vel")) == 1, n.topics)
remap["/cmd_vel"] = "/robot1/cmd_vel"
n = chain(["/cmd_vel"], {"/robot1/cmd_vel": (TWIST, [strict])})
remap.clear()
n.deliver("/robot1/cmd_vel", strict, b"1234")
check("a remapped topic is chained under its real name", len(links(n, "/robot1/cmd_vel")) == 1, n.topics)
n = chain(["/cmd_vle"], {"/cmd_vel": (TWIST, [strict])})
for _ in range(8):
    look(n)
check("a topic that never appears is named, once", sum("/cmd_vle" in x and "nobody" in x for x in logged) == 1, logged)
n = chain(["/cmd_vel"], {"/cmd_vel": (TWIST, [strict]), "/robot2/quaill/chain": (LINK, [strict]), "/arm/_action/status": ("x/msg/Y", [strict]), "/scan": ("x/msg/Scan", [strict])}, discover=True)
check("discover: no links about links, no hidden topics (rosbag2 leaves them out)", {"/scan", "/cmd_vel"} <= set(n.subs) and not {"/robot2/quaill/chain", "/quaill/chain", "/arm/_action/status"} & set(n.subs), set(n.subs))

# publishers that come later and offer less
n = chain(["/scan"], {"/scan": ("x/msg/Scan", [])})
graph["/scan"][1].append(loose)
look(n)
n.deliver("/scan", loose, b"1234")
check("a best effort publisher that comes after a listener is heard", len(links(n, "/scan")) == 1)
n = chain(["/map"], {"/map": ("x/msg/Map", [latched])})
graph["/map"][1].append(strict)
look(n)
n.deliver("/map", strict, b"1234")
check("one that isn't latched, after a latched one, is heard, and nothing latched comes twice", len(links(n, "/map")) == 1 and n.subs["/map"][0].qos.durability == "volatile")
n = chain(["/cmd_vel"], {"/cmd_vel": (TWIST, [strict])})
first = n.subs["/cmd_vel"][0]
graph["/cmd_vel"][1].append(latched)
for _ in range(3):
    look(n)
check("otherwise the subscription stays as it is", n.subs["/cmd_vel"] == [first])

# a session name from the settings, used twice
home = str(Path(work.name) / "same-name")
names = [chain(["/cmd_vel"], {"/cmd_vel": (TWIST, [strict])}, folder=home, session_id="truck-7").session_id for _ in range(3)]
check("a session name from the settings is never used twice: its links begin at 1 again", names[0] == "truck-7" and len(set(names)) == 3 and all(x.startswith("truck-7") for x in names), names)

# simulated time
n = chain(["/cmd_vel"], {"/cmd_vel": (TWIST, [strict])}, use_sim_time=True, now=0)
before = set(n.subs)
n.now = 10**9
look(n)
check("simulated time: said, no link before the clock runs, and the timers don't wait for it", any("--use-sim-time" in x for x in logged) and not before and "/cmd_vel" in n.subs and all(t.clock == "steady" for t in n.timers), (before, logged))
n = chain(["/cmd_vel"], {"/cmd_vel": (TWIST, [strict])})
check("without it nothing is said about it", not any("sim" in x for x in logged), logged)

# the timestamp authority
real = chain_node.ChainNode._timestamp
chain_node.ChainNode._timestamp = lambda self, link: time.sleep(0.4) or {"tsa": "x", "tsr_der_hex": link}
n = chain(["/cmd_vel"], {"/cmd_vel": (TWIST, [strict])}, tsa_url="http://localhost/none")
n.deliver("/cmd_vel", strict, b"1234")
t = time.monotonic()
n._witness_tick()
took = time.monotonic() - t
saved = json.loads(n.witness_path.read_text())["entries"]
check("a slow authority doesn't hold up the chain, and the head is saved at once", took < 0.3 and len(saved) == 1, took)
n.deliver("/cmd_vel", strict, b"5678")
order = []
write = n._write_state
n._write_state = lambda clean_end: (order.append((clean_end, time.monotonic())), write(clean_end))
t = time.monotonic()
n.shutdown_clean()
saved = json.loads(n.witness_path.read_text())["entries"]
check("a clean stop writes its state first and then waits for the receipts", order[-1][0] and order[-1][1] - t < 0.35 and [e["rfc3161"].get("tsr_der_hex") for e in saved] == [e["link"] for e in saved] and len(saved) == 2, saved)
chain_node.ChainNode._timestamp = real

# how a session ends
folder = str(Path(work.name) / "ends")


def main(steps, **params):
    graph.clear()
    graph.update({"/cmd_vel": [TWIST, [strict]]})
    given.clear()
    given.update({"topics": ["/cmd_vel"], "sign": False, "state_dir": folder, **params})
    logged.clear()
    state.ok, state.steps = True, steps
    try:
        chain_node.main()
    except Exception as e:
        return e


def fault(n):
    raise RuntimeError("a fault in a callback")


said = main([lambda n: n.deliver("/cmd_vel", strict, b"1234")])
check("a clean stop says CLEAN_SHUTDOWN", said is None and events(state.node) == ["START", "CLEAN_SHUTDOWN"], (said, events(state.node)))
said = main([fault])
check("a fault inside the sidecar isn't written down as a clean shutdown", isinstance(said, RuntimeError) and events(state.node) == ["START"], events(state.node))
main([])
check("and the next start says CRASH_NOTE", events(state.node) == ["CRASH_NOTE", "START", "CLEAN_SHUTDOWN"], events(state.node))
main([])
check("after a clean stop it doesn't", events(state.node) == ["START", "CLEAN_SHUTDOWN"], events(state.node))
for text in ("", "[]", '{"clean_e'):
    (Path(folder) / "session.json").write_text(text)
    main([])
    check(f"a state file cut off by a power cut ({text!r}) is no clean end", events(state.node)[:2] == ["CRASH_NOTE", "START"], events(state.node))
replace = os.replace


def full(*_):
    raise OSError(28, "No space left on device")


n = chain(["/cmd_vel"], {"/cmd_vel": (TWIST, [strict])})
n.deliver("/cmd_vel", strict, b"1234")
os.replace = full
try:
    n._witness_tick()
    n.deliver("/cmd_vel", strict, b"5678")
    ok = len(links(n, "/cmd_vel")) == 2 and any("cannot write" in x for x in logged)
except OSError as e:
    ok = e
finally:
    os.replace = replace
check("a full disk is said and doesn't end the chain", ok is True, ok)
if os.name != "nt":
    n = chain(["/cmd_vel"], {"/cmd_vel": (TWIST, [strict])}, sign=True)
    check("nobody else can read the new device key", (n.state_dir / "device.key.pem").stat().st_mode & 0o77 == 0)


# who is driving
def control(**params):
    graph.clear()
    given.clear()
    given.update(params)
    logged.clear()
    return control_mode_node.ControlModeNode()


def last(n):
    n.timers[0].call()  # the heartbeat
    m = n.sent["/quaill/control_mode"][-1]
    return m.mode, m.operator_ref


String = sys.modules["std_msgs.msg"].String
for text, want in (("AUTONOMOUS", (1, "")), ("MANUAL:op-7", (4, "op-7")), ('{"mode": 4, "operator_ref": "op-7"}', (4, "op-7")), ('{"mode_name": "manual"}', (4, "")), ('{"mode": "4"}', (4, "")), ('{"reason": "still here"}', (1, "")), ("TELEOP", (0, "")), ('{"mode_name": "TELEOP"}', (0, "")), ('{"mode": 300}', (0, "")), ('{"mode": -1}', (0, "")), ('{"mode": [4]}', (0, "")), ("", (0, ""))):
    n = control()
    n._on_string(String(data="AUTONOMOUS"))
    n._on_string(String(data=text))
    check(f"after AUTONOMOUS the source says {text!r}", last(n) == want and (want[0] != 0 or len(logged) > 1), last(n))
n = control()
beat = n.timers[0].call
beat()
early = n.sent["/quaill/control_mode"][-1].reason
graph["/quaill/mode_source"] = ["std_msgs/msg/String", [strict]]
beat()
with_it = n.sent["/quaill/control_mode"][-1].reason
del graph["/quaill/mode_source"]
beat()
check("a repeated mode says so when its source has left, and not before", (early, with_it) == ("", "") and "nobody publishes" in n.sent["/quaill/control_mode"][-1].reason, (early, with_it, n.sent["/quaill/control_mode"][-1].reason))
n = control(source="autoware_operation_mode")
check("Autoware's operation mode is latched, so a late start still gets it", n.subs["/api/operation_mode/state"][0].qos.durability == "latched")
n = control()
check("a mode source that isn't latched can still be heard", heard(strict, n.subs["/quaill/mode_source"][0].qos))
state.ok = False
try:
    control_mode_node.main()
    ok = True
except Down as e:
    ok = repr(e)
check("SIGTERM ends the control node without a traceback", ok is True, ok)
graph.clear()
given.clear()
m = mode_manager.ModeManager()
at_start = len(m.sent["/quaill/mode_source"])
m._tick()
check("the demo robot repeats its mode for whoever comes later", len(m.sent["/quaill/mode_source"]) == at_start + 1 and "AUTONOMOUS" in m.sent["/quaill/mode_source"][-1].data)
print("\nsidecar ok" if not bad else f"\n{bad} FAILED")
raise SystemExit(1 if bad else 0)
