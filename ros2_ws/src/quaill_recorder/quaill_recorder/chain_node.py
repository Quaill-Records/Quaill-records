"""quaill_chain: subscribes RAW to the configured topics, publishes one ChainLink per message,
writes session markers (START / CLEAN_SHUTDOWN / CRASH_NOTE) and periodic witness heads.

Run it next to `ros2 bag record`. The bag then contains the robot's own topics plus
/quaill/chain and /quaill/session, which is what the checker grades.

Design notes
- Raw subscriptions give the exact serialized bytes the publisher sent. rosbag2 stores those same
  bytes, so the checker can recompute every hash from the bag.
- The link carries the node's own receive time (recv_time), not the bag's log_time, which this
  node cannot know. The checker pairs by content hash and compares the two clocks.
- Session markers are published with TRANSIENT_LOCAL durability so a bag recorder that starts a
  moment later still receives START.
- The state file tells the next run whether this one ended cleanly. kill -9 leaves it dirty, and
  the next start publishes CRASH_NOTE before START. That is how the checker tells a crash from a cut.
- The witness file is written by this node, so on its own it is NOT an outside witness. It becomes
  one when its heads reach a party the robot maker does not control (optional RFC 3161 below).

Testing on real hardware soon.
"""
from __future__ import annotations

import json
import os
import signal
import time
import uuid
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message

from quaill_msgs.msg import ChainLink, SessionEvent

from .hashing import GENESIS, as_stored, link_hash, message_hash

CHAIN_TOPIC = "/quaill/chain"
SESSION_TOPIC = "/quaill/session"
CONTROL_TOPIC = "/quaill/control_mode"
SOURCES_TOPIC = "/quaill/sources"  # which programs are connected to the command topics (sources_node.py)
NEVER_CHAIN = {CHAIN_TOPIC, "/rosout", "/parameter_events"}
LINK_TYPE = "quaill_msgs/msg/ChainLink"  # never chained, whatever the topic is called: a link about a link would never end
RECEIPTS_WAITING = 6  # requests to the timestamp authority that may be open at once
RECEIPT_WAIT_S = 12.0  # how long shutdown waits for the last ones, after everything else is written
MARKER_WAIT_S = 2.0  # how long shutdown waits for its own CLEAN_SHUTDOWN to come back; launch sends SIGTERM after 5 s


def _iso(ns: int) -> str:
    return datetime.fromtimestamp(ns / 1e9, tz=timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"


class ChainNode(Node):
    def __init__(self) -> None:
        super().__init__("quaill_chain")
        self.declare_parameter("topics", ["/cmd_vel", "/odom"])
        self.declare_parameter("chain_quaill_topics", True)
        self.declare_parameter("discover", False)
        self.declare_parameter("state_dir", str(Path.home() / ".quaill"))
        self.declare_parameter("witness_every_s", 10.0)
        self.declare_parameter("software_version", "unknown")
        self.declare_parameter("session_id", "")
        self.declare_parameter("tsa_url", "")  # optional RFC 3161 timestamp authority, e.g. https://freetsa.org/tsr
        self.declare_parameter("sign", True)  # sign each link with a device key (needs python3-cryptography)
        self.declare_parameter("key_path", "")  # PEM private key (Ed25519 or P-256); default <state_dir>/device.key.pem, generated on first run
        self.declare_parameter("key_type", "ed25519")  # type of a key generated on first run: ed25519 or p256; an existing key file keeps its own type

        self.topics = list(dict.fromkeys(self.resolve_topic_name(t) for t in self.get_parameter("topics").value if t))  # "cmd_vel" and remapped names become the names that ROS lists
        if self.get_parameter("chain_quaill_topics").value:
            for t in (CONTROL_TOPIC, SESSION_TOPIC, SOURCES_TOPIC):
                if t not in self.topics:
                    self.topics.append(t)
        self.discover = bool(self.get_parameter("discover").value)
        self.state_dir = Path(self.get_parameter("state_dir").value).expanduser()
        self.state_dir.mkdir(parents=True, exist_ok=True)
        self.state_path = self.state_dir / "session.json"
        self.software_version = str(self.get_parameter("software_version").value)
        self.session_id = str(self.get_parameter("session_id").value) or f"s-{uuid.uuid4().hex[:8]}"
        if (self.state_dir / f"witness-{self.session_id}.json").exists() or self._last_session().startswith(self.session_id):
            self.session_id += f"-{uuid.uuid4().hex[:8]}"  # a name from the settings, used before: the links begin at 1 again, and under the same name that reads as a broken chain
        self.witness_path = self.state_dir / f"witness-{self.session_id}.json"  # one file per session; point the checker at the directory
        self.tsa_url = str(self.get_parameter("tsa_url").value)

        self.prev = GENESIS
        self.seq = 0
        self.head_recv = 0
        self.witness_entries: list[dict] = []
        self.subscribed: dict[str, object] = {}
        self.asked: dict[str, tuple] = {}  # topic -> (message type, what we asked its publishers for)
        self.looks = 0
        self.receipts: list = []  # (witness entry, request to the timestamp authority that is still open)
        self.asker = ThreadPoolExecutor(max_workers=1) if self.tsa_url else None  # a slow authority must not hold up the chain
        self.key = None
        self.key_type = ""
        self.key_id = ""
        self.pub_hex = ""
        self._closing = False
        self._marker_pending = False
        if bool(self.get_parameter("sign").value):
            self._load_or_create_key(str(self.get_parameter("key_path").value) or str(self.state_dir / "device.key.pem"), str(self.get_parameter("key_type").value))

        reliable = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1000, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
        latched = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_chain = self.create_publisher(ChainLink, CHAIN_TOPIC, reliable)
        self.pub_session = self.create_publisher(SessionEvent, SESSION_TOPIC, latched)

        self.simulated = bool(self.get_parameter("use_sim_time").value)
        if self.simulated:
            self.get_logger().warning("use_sim_time is on, so the links carry simulated time. Record with `ros2 bag record --use-sim-time` too, or the checker will find that the times in the bag were moved")
        self._start_session()
        steady = Clock(clock_type=ClockType.STEADY_TIME)  # looking for topics and saving heads goes on when a simulation is paused or not running yet
        self.create_timer(2.0, self._discover_and_subscribe, clock=steady)
        self.create_timer(float(self.get_parameter("witness_every_s").value), self._witness_tick, clock=steady)
        self._discover_and_subscribe()
        self.get_logger().info(f"quaill_chain session {self.session_id}; chaining {self.topics}{' + discovered topics' if self.discover else ''}")

    # ---- device key ----
    def _load_or_create_key(self, path: str, key_type: str = "ed25519") -> None:
        """Ed25519 or ECDSA P-256 device key (see quaill/keys.py for the formats the checker accepts). The private
        key should live where the log does NOT (TPM, secure element, or at least a different host); a key file next
        to the bag only proves self-consistency."""
        try:
            import hashlib

            from cryptography.hazmat.primitives import hashes, serialization
            from cryptography.hazmat.primitives.asymmetric import ec
            from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey
            from cryptography.hazmat.primitives.asymmetric.utils import decode_dss_signature
        except Exception as e:
            self.get_logger().warning(f"signing disabled: python3-cryptography not available ({e})")
            return
        p = Path(path).expanduser()
        if p.is_file():
            key = serialization.load_pem_private_key(p.read_bytes(), password=None)
        elif key_type == "p256":
            key = ec.generate_private_key(ec.SECP256R1())
        elif key_type == "ed25519":
            key = Ed25519PrivateKey.generate()
        else:
            self.get_logger().error(f"signing disabled: unknown key_type {key_type!r} (ed25519 or p256)")
            return
        if not p.is_file():
            p.parent.mkdir(parents=True, exist_ok=True)
            with open(os.open(p, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "wb") as f:  # nobody else on this computer may read it
                f.write(key.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8, serialization.NoEncryption()))
            self.get_logger().warning(f"generated a new device key at {p}; back it up and keep it off the log host")
        if isinstance(key, Ed25519PrivateKey):
            self.key_type = "ed25519"
            pub_raw = key.public_key().public_bytes(serialization.Encoding.Raw, serialization.PublicFormat.Raw)
            self._sign = key.sign
        elif isinstance(key, ec.EllipticCurvePrivateKey) and isinstance(key.curve, ec.SECP256R1):
            self.key_type = "p256"
            pub_raw = key.public_key().public_bytes(serialization.Encoding.X962, serialization.PublicFormat.UncompressedPoint)  # key_id is over these 65 bytes
            n = 0xFFFFFFFF00000000FFFFFFFFFFFFFFFFBCE6FAADA7179E84F3B9CAC2FC632551

            def _sign(msg: bytes) -> bytes:  # 64-byte r||s, low-S: the only form the checker accepts
                r, s = decode_dss_signature(key.sign(msg, ec.ECDSA(hashes.SHA256())))
                if s > n // 2:
                    s = n - s
                return r.to_bytes(32, "big") + s.to_bytes(32, "big")

            self._sign = _sign
        else:
            self.get_logger().error(f"signing disabled: {p} is neither an Ed25519 nor a P-256 private key")
            return
        (p.parent / "device.pubkey.pem").write_bytes(key.public_key().public_bytes(serialization.Encoding.PEM, serialization.PublicFormat.SubjectPublicKeyInfo))
        self.key = key
        self.pub_hex = pub_raw.hex()
        self.key_id = hashlib.sha256(pub_raw).hexdigest()[:16]
        self.get_logger().info(f"signing links with {self.key_type} device key {self.key_id}; public key at {p.parent / 'device.pubkey.pem'}")

    # ---- session markers ----
    def _session_msg(self, event: str, prev_session_id: str = "", note: str = "") -> SessionEvent:
        m = SessionEvent()
        m.stamp = self.get_clock().now().to_msg()
        m.event = event
        m.session_id = self.session_id
        m.prev_session_id = prev_session_id
        m.software_version = self.software_version
        m.note = note
        m.device_pubkey = self.pub_hex if event == "START" else ""
        return m

    def _publish_session(self, event: str, prev_session_id: str = "", note: str = "") -> None:
        self.pub_session.publish(self._session_msg(event, prev_session_id, note))

    def _last_session(self) -> str:
        try:
            return str(json.loads(self.state_path.read_text()).get("session_id", ""))
        except (OSError, ValueError, AttributeError):
            return ""

    def _start_session(self) -> None:
        prev = None
        if self.state_path.is_file():
            try:
                prev = json.loads(self.state_path.read_text())
            except Exception:
                prev = None
            if not isinstance(prev, dict):  # a power cut can leave this file empty: that is no clean end either
                prev = {"clean_end": False}
        if prev and not prev.get("clean_end"):
            self._publish_session("CRASH_NOTE", prev_session_id=prev.get("session_id", ""), note=f"previous session ended unexpectedly; last chain seq {prev.get('seq', '?')} at {prev.get('updated', '?')}")
            self.get_logger().warning(f"previous session {prev.get('session_id')} did not end cleanly; CRASH_NOTE published")
        self._publish_session("START", note="quaill_recorder 0.0.2")
        self._write_state(clean_end=False)

    def _write_state(self, clean_end: bool) -> None:
        self._save(self.state_path, json.dumps({"session_id": self.session_id, "seq": self.seq, "head": self.prev, "updated": _iso(time.time_ns()), "clean_end": clean_end}))

    def _save(self, path: Path, text: str) -> None:
        """a full disk must not end the chain: the links go into the bag, not into this file"""
        tmp = path.with_suffix(".tmp")
        try:
            tmp.write_text(text)
            os.replace(tmp, path)
        except OSError as e:
            self.get_logger().error(f"cannot write {path}: {e}")

    def shutdown_clean(self) -> None:
        # Spin has stopped, so keep spinning until our own subscription hands back this marker and chains it: the
        # chain goes through the same path as every other message. An unchained CLEAN_SHUTDOWN proves nothing to the
        # checker (anyone can append one).
        self._marker_pending = SESSION_TOPIC in self.subscribed
        self._publish_session("CLEAN_SHUTDOWN")
        deadline = time.monotonic() + MARKER_WAIT_S
        while self._marker_pending and time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.05)
        if self._marker_pending:
            self.get_logger().warning(f"CLEAN_SHUTDOWN did not come back within {MARKER_WAIT_S} s; it is in the bag without a chain link")
        self._closing = True
        self._witness_tick(final=True)
        self._write_state(clean_end=True)
        time.sleep(0.3)  # let the publisher flush before the process exits
        if self.asker is not None:  # last, because launch kills a node that takes longer than 10 s. A receipt that is lost here can be had later: quaill stamp
            deadline = time.monotonic() + RECEIPT_WAIT_S
            while not all(f.done() for _, f in self.receipts) and time.monotonic() < deadline:
                time.sleep(0.05)
            if self._take_receipts():
                self._save_witness()
            self.asker.shutdown(wait=False, cancel_futures=True)

    # ---- subscriptions ----
    def _qos_for(self, topic: str) -> QoSProfile:
        infos = self.get_publishers_info_by_topic(topic)
        reliability = ReliabilityPolicy.RELIABLE
        durability = DurabilityPolicy.VOLATILE
        if infos:
            if any(i.qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT for i in infos):
                reliability = ReliabilityPolicy.BEST_EFFORT
            if all(i.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL for i in infos):
                durability = DurabilityPolicy.TRANSIENT_LOCAL
        return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=100, reliability=reliability, durability=durability)

    def _discover_and_subscribe(self) -> None:
        if self.simulated and self.get_clock().now().nanoseconds == 0:  # /clock hasn't come yet: a link made now would say 1970
            return
        available = dict(self.get_topic_names_and_types())
        self.looks += 1
        wanted = set(self.topics)
        if self.discover:  # hidden topics (a part of the name begins with _) are left out, as `ros2 bag record` leaves them out
            wanted |= {t for t in available if t not in NEVER_CHAIN and "/_" not in t}
        if self.looks == 6 and (absent := sorted(t for t in self.topics if t not in available and not t.startswith("/quaill/"))):
            self.get_logger().warning(f"nobody has published or listened to {', '.join(absent)} so far, so nothing on it is chained. Is the name right? It is chained as soon as it appears")
        for topic in sorted(wanted):
            if topic in NEVER_CHAIN or topic not in available:
                continue
            if topic in self.subscribed:
                self._loosen(topic)
                continue
            types = available[topic]
            if not types or types[0] == LINK_TYPE:
                continue
            try:
                msg_type = get_message(types[0])
            except Exception as e:  # type not installed locally; cannot subscribe raw without it
                self.get_logger().warning(f"cannot subscribe to {topic} ({types[0]}): {e}")
                self.subscribed[topic] = None
                continue
            self._listen(topic, msg_type, self._qos_for(topic))
            self.get_logger().info(f"chaining {topic} ({types[0]})")

    def _listen(self, topic: str, msg_type, qos: QoSProfile) -> None:
        self.asked[topic] = (msg_type, qos)
        self.subscribed[topic] = self.create_subscription(msg_type, topic, lambda data, t=topic: self._on_raw(t, data), qos, raw=True)

    def _loosen(self, topic: str) -> None:
        """A publisher that came after us may offer less than we asked for (best effort, not latched). ROS then delivers nothing
        from it, while the bag has it, so ask for less."""
        if topic not in self.asked:
            return
        msg_type, had = self.asked[topic]
        now = self._qos_for(topic)
        strict = had.reliability == ReliabilityPolicy.RELIABLE and now.reliability == ReliabilityPolicy.BEST_EFFORT
        latched = had.durability == DurabilityPolicy.TRANSIENT_LOCAL and now.durability == DurabilityPolicy.VOLATILE
        if not (strict or latched):
            return
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=100, reliability=now.reliability, durability=DurabilityPolicy.VOLATILE)  # not latched again: those messages have their links
        self.destroy_subscription(self.subscribed[topic])
        self._listen(topic, msg_type, qos)
        self.get_logger().info(f"listening to {topic} again, because a new publisher offers less than the ones before")

    def _on_raw(self, topic: str, data: bytes) -> None:
        if self._closing:
            return
        self._chain(topic, as_stored(bytes(data)))
        if topic == SESSION_TOPIC:
            self._marker_pending = False

    def _chain(self, topic: str, data: bytes) -> None:
        recv = self.get_clock().now().nanoseconds
        mh = message_hash(topic, data)
        self.seq += 1
        link = link_hash(self.prev, mh, self.seq, recv, topic)
        m = ChainLink()
        m.session_id = self.session_id
        m.seq = self.seq
        m.topic = topic
        m.msg_sha256 = mh
        m.prev = self.prev
        m.link = link
        m.recv_time = recv
        if self.key is not None:
            m.key_id = self.key_id
            m.sig = self._sign(bytes.fromhex(link)).hex()
        self.pub_chain.publish(m)
        self.prev = link
        self.head_recv = recv

    # ---- witness ----
    def _witness_tick(self, final: bool = False) -> None:
        if self.seq == 0:
            return
        came = self._take_receipts()
        if self.witness_entries and self.witness_entries[-1]["seq"] == self.seq and not final:
            if came:
                self._save_witness()
            return
        entry = {"session_id": self.session_id, "seq": self.seq, "link": self.prev, "recv_time": self.head_recv, "key_id": self.key_id, "witnessed_at": _iso(time.time_ns())}
        if self.asker is not None:
            if len(self.receipts) < RECEIPTS_WAITING:
                self.receipts.append((entry, self.asker.submit(self._timestamp, self.prev)))
            else:
                entry["rfc3161"] = {"tsa": self.tsa_url, "error": "not asked for, because earlier requests are still open (quaill stamp asks later)"}
        self.witness_entries.append(entry)
        self._save_witness()
        self._write_state(clean_end=False)

    def _take_receipts(self) -> bool:
        """puts the answers that have come into their entries"""
        done = [(e, f) for e, f in self.receipts if f.done()]
        self.receipts = [(e, f) for e, f in self.receipts if not f.done()]
        for entry, f in done:
            entry["rfc3161"] = f.result()
        return bool(done)

    def _save_witness(self) -> None:
        self._save(
            self.witness_path,
            json.dumps(
                {
                    "type": "quaill-recorder-witness",
                    "version": "0.0.2",
                    "note": "Written by the recorder itself. It is an OUTSIDE witness only once these heads reach a party the robot maker does not control "
                    "(an RFC 3161 receipt per entry when tsa_url is set, or a copy pushed to a third party as it is written).",
                    "session_id": self.session_id,
                    "entries": self.witness_entries,
                },
                indent=1,
            ),
        )

    def _timestamp(self, link_hex: str) -> dict:
        """Optional RFC 3161 receipt for the chain head. Needs `pip install rfc3161ng`."""
        try:
            import rfc3161ng  # type: ignore

            rt = rfc3161ng.RemoteTimestamper(self.tsa_url, hashname="sha256", include_tsa_certificate=True)  # the checker needs the TSA certificate to check the signature
            tsr = rt.timestamp(data=bytes.fromhex(link_hex))
            return {"tsa": self.tsa_url, "tsr_der_hex": bytes(tsr).hex()}
        except Exception as e:
            return {"tsa": self.tsa_url, "error": str(e)}


def main(args=None) -> None:
    # rclpy's own Ctrl+C handler shuts the context down before CLEAN_SHUTDOWN can be published, and a
    # KeyboardInterrupt can land inside a callback, after a link took its seq but before it was published,
    # which reads as a removed link. So a signal only sets a flag; the current message always finishes.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stop: list[int] = []
    for sig in (signal.SIGINT, signal.SIGTERM):  # launch escalates to SIGTERM; a slow timestamp request must not lose the marker
        signal.signal(sig, lambda signum, frame: stop.append(signum))
    node = ChainNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    broke = False
    try:
        while rclpy.ok() and not stop:
            executor.spin_once(timeout_sec=0.1)
    except ExternalShutdownException:
        pass
    except BaseException:  # a fault in here is a crash: no CLEAN_SHUTDOWN, and the state file stays as it is, so the next start says CRASH_NOTE
        broke = True
        raise
    finally:
        try:
            if not broke:
                node.shutdown_clean()
        finally:
            executor.shutdown()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    main()
