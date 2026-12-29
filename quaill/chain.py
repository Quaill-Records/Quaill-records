"""Hash chain: build (for recorders) and verify (for the checker), plus the outside witness.

One link per message on every non-chain channel, in the order the recorder saw them:
    msg_sha256 = sha256(topic || 0 || serialized bytes)
    link       = sha256(prev || msg_sha256 || seq || recv_time || topic)
The checker pairs links to messages BY CONTENT HASH, never by the bag's log_time: a sidecar
node that publishes links cannot know what time rosbag2 will stamp on the original message.
Editing or removing a message breaks the chain. Cutting the END of the log does not: only an
outside witness (a party the robot maker does not control) holding a later chain head shows that.

Sessions: a recorder that restarts mid-bag starts a NEW chain (seq 1, prev = zeros) under a new
session_id. Each session's chain is verified on its own; witness entries carry the session_id.
"""
from __future__ import annotations

import bisect
import fnmatch
import json
from collections import Counter, defaultdict
from dataclasses import dataclass, field
from pathlib import Path

from .findings import NS, Finding, fmt_abs, fmt_dur, fmt_rel
from .mcapio import CHAIN_TOPIC, CONTROL_TOPIC, GENESIS, SESSION_TOPIC, LogFile, Msg, link_hash, message_hash
from .receipts import ReceiptResult
from .receipts import verify as verify_receipt

LINK_KEYS = ("seq", "topic", "msg_sha256", "prev", "link", "recv_time")
ORDER_TOLERANCE = 1 * NS  # bag log_time may differ a little from the sidecar's receive order
SKEW_TOLERANCE = 5 * NS  # sidecar clock vs bag clock on the same robot
ANCHOR_TOLERANCE = 2 * NS  # how far a duplicate may sit from where the recorder's own clock places it, relative to a paired neighbour
START_JITTER = NS // 4  # a restarted recorder chains nothing before its START; this only absorbs delivery jitter into the bag
DISCOVERY_TOLERANCE = 5 * NS  # rosbag2 subscribes to a topic a moment after it appears (longer on a loaded CI runner); the sidecar may chain a few messages first
MOVE_TOLERANCE = 2 * NS  # a message may sit this far in bag time from where its signed recv_time places it (two subscribers on one host; the same bound as ANCHOR_TOLERANCE, which real CI bags stay inside)
LATE_START = 10 * NS  # a beginning shorter than this that isn't in the file is what `ros2 bag record` leaves out when both are started together
UNSEEN_TAIL = 60 * NS  # the recorder writes a witness head every 10 s; more than this without one, and the witness doesn't speak for the end
LATE_RECEIPT = 3600 * NS  # an outside stamp this long after the message it is for says little about the time in between
SOURCES_TOPIC = "/quaill/sources"  # which programs were connected (checks/sources.py)
NOT_EXPECTED_CHAINED = {"/rosout", "/parameter_events"}  # ROS plumbing that nobody chains
DEFAULT_OPERATOR_PATTERNS = ["*teleop*", "*joy*", "*remote*", "*manual*", "*operator*"]  # topics that carry a human's commands (checks/control.py uses the same list)


class ChainBuilder:
    def __init__(self, session_id: str = "", signer=None) -> None:
        self.session_id = session_id
        self.signer = signer  # quaill.keys.Signer or None
        self.prev = GENESIS
        self.seq = 0
        self.links: list[dict] = []

    def add(self, topic: str, data: bytes, recv_time: int) -> dict:
        mh = message_hash(topic, data)
        self.seq += 1
        link = link_hash(self.prev, mh, self.seq, recv_time, topic)
        rec = {"session_id": self.session_id, "seq": self.seq, "topic": topic, "msg_sha256": mh, "prev": self.prev, "link": link, "recv_time": int(recv_time), "key_id": "", "sig": ""}
        if self.signer is not None:
            rec["key_id"] = self.signer.key_id
            rec["sig"] = self.signer.sign_link(link)
        self.prev = link
        self.links.append(rec)
        return rec


@dataclass
class Segment:
    session_id: str
    links: list[dict]

    @property
    def last(self) -> dict:
        return self.links[-1]


@dataclass
class ChainResult:
    present: bool = False
    links: list[dict] = field(default_factory=list)
    segments: list[Segment] = field(default_factory=list)
    last_seq: int | None = None
    last_link: str | None = None
    last_time: int | None = None  # recv_time of the last link of the last segment
    matched_time: dict[tuple[str, int], int] = field(default_factory=dict)  # (session, seq) -> log_time of the matched message
    signed_time: dict[int, int] = field(default_factory=dict)  # id(message) -> where its signed recv_time places it on the bag's clock
    moved: int = 0  # messages whose bag log_time disagrees with that placement
    unlinked_ids: set[int] = field(default_factory=set)  # id(message) without a link, on a topic and at a time that the chain covered
    matched_ids: set[int] = field(default_factory=set)  # id(message) of every message a link was paired with (any session, clock steps or not)
    chained_topics: set[str] = field(default_factory=set)  # topics the chain holds at least one link for: the chain node was subscribed to them
    witness_present: bool = False
    witness_from_log: bool = False  # found next to the log, not named by the person checking: the log holder's word, not an outside witness
    witness_later_session: bool = False  # the witness holds heads of a session that began after this file ends: the end is not confirmed
    witnessed_through_seq: int | None = None  # in the last segment
    witnessed_through_time: int | None = None
    truncated: bool = False
    open_points: list[str] = field(default_factory=list)  # what stays open although nothing failed: no L1 PASS while there is one
    receipts: list[dict] = field(default_factory=list)  # one per witness head that carries an RFC 3161 receipt
    findings: list[Finding] = field(default_factory=list)

    @property
    def complete_per_witness(self) -> bool:
        return self.witness_confirms and self.witnessed_through_seq == self.last_seq

    @property
    def witness_confirms(self) -> bool:
        # the only basis for L1 PASS: a witness the person checking named (not one that came with the log) that matches the log's last
        # session and knows no session after it
        return self.witness_present and not self.witness_from_log and not self.truncated and not self.witness_later_session and self.witnessed_through_seq is not None


def load_witness(path: str | None) -> dict | None:
    """One witness file, or a directory of them (one per recorder session). Entries get a session_id."""
    if not path:
        return None
    p = Path(path)
    files = sorted(p.glob("*.json")) if p.is_dir() else [p]
    entries: list[dict] = []
    for f in files:
        with f.open("r", encoding="utf-8") as fh:
            w = json.load(fh)
        if not isinstance(w, dict) or "entries" not in w:
            if p.is_dir():
                continue  # unrelated json in the directory
            raise ValueError(f"{f} has no 'entries' list")
        sid = str(w.get("session_id") or "")
        if not isinstance(w["entries"], list):
            raise ValueError(f"{f}: 'entries' must be a list")
        for e in w["entries"]:
            if not (isinstance(e, dict) and "seq" in e and "link" in e):
                continue
            e = dict(e)
            try:
                e["seq"] = int(e["seq"])
            except (TypeError, ValueError):
                raise ValueError(f"{f}: entry has a seq that is not a whole number: {e['seq']!r}") from None
            if not isinstance(e["link"], str):
                raise ValueError(f"{f}: entry seq {e['seq']} has a link that is not a string")
            if e.get("recv_time") is not None:
                try:
                    e["recv_time"] = int(e["recv_time"])
                except (TypeError, ValueError):
                    raise ValueError(f"{f}: entry seq {e['seq']} has a recv_time that is not a whole number: {e['recv_time']!r}") from None
            e.setdefault("session_id", sid)
            entries.append(e)
    if p.is_dir() and not entries:
        raise ValueError(f"no witness files with entries in {p}")
    return {"entries": entries, "files": [str(f) for f in files]}


def _missing_before(s: Segment) -> tuple[int, bool]:
    """(links of this session before the first one in the file, was that more than the usual late start?). The numbers are
    signed, so it goes by them: more links than the file holds for its first LATE_START"""
    n, t0 = s.links[0]["seq"] - 1, s.links[0]["recv_time"]
    return n, n > sum(1 for d in s.links if d["recv_time"] - t0 <= LATE_START)


def _span(times: list[int], start: int) -> str:
    t0, t1 = min(times), max(times)
    return fmt_rel(t0, start) if t0 == t1 else f"{fmt_rel(t0, start)} to {fmt_rel(t1, start)}"


def _announced_keys(log: LogFile, segs: list[Segment] | None = None) -> dict[str, str]:
    """session_id -> device_pubkey hex announced on START events inside the bag. A START marker names the robot's
    session; the chain session it was chained in (if any) gets the same key, so a chain session finds the key its
    own START announced even when the two ids differ."""
    from .mcapio import SESSION_TOPIC

    chain_session_of = {d["msg_sha256"]: s.session_id for s in (segs or []) for d in s.links}
    out: dict[str, str] = {}
    for m in log.by_topic(SESSION_TOPIC):
        d = m.body()
        if isinstance(d, dict) and d.get("event") == "START" and d.get("device_pubkey"):
            out[str(d.get("session_id") or "")] = str(d["device_pubkey"])
            cs = chain_session_of.get(m.hash)
            if cs is not None:
                out.setdefault(cs, str(d["device_pubkey"]))
    return out


def verify_signatures(log: LogFile, segs: list[Segment], trusted_pub: str | None, F: list[Finding], start: int, trusted_from_log: bool = False) -> None:
    """Checks link signatures. trusted_pub: path to a public key the caller trusts (PEM or hex), or None. Ed25519 and
    ECDSA P-256 keys are both accepted; the type comes from the key itself (quaill/keys.py), so one chain signed by
    keys of two types has two key ids and is caught as KEY_CHANGED like any other key change."""
    from .keys import CRYPTO, Verifier, key_id

    signed = [d for s in segs for d in s.links if d.get("sig")]
    if not CRYPTO and (signed or trusted_pub):
        F.append(Finding("SIGNATURE_UNCHECKED", "L1", "warn", "the 'cryptography' package is not installed, so link signatures were not checked" + (" and the supplied public key was not used" if trusted_pub else "")))
        return
    trusted = None
    kname = "the key file found next to the log" if trusted_from_log else "the supplied device key"  # a key file that came with the log is the log holder's word
    if trusted_pub:
        try:
            trusted = Verifier.load(trusted_pub)
        except Exception as e:
            F.append(Finding("PUBKEY_UNREADABLE", "L1", "fail", f"could not read the supplied public key {trusted_pub}: {e}; the chain was not checked against it"))
    announced = _announced_keys(log, segs)
    if not signed:
        if trusted is not None:  # the caller expects this device's signatures; a chain without any was not made by that key
            F.append(Finding("KEY_MISMATCH", "L1", "fail", f"a device key ({trusted.key_id}) was supplied, but no link carries a signature: this chain was not produced by that key (rebuilt without signing, or the recorder never signed)"))
        elif announced:  # the bag's own START marker says the recorder had a key; a recorder with a key signs every link
            try:
                ids = sorted({Verifier.from_hex(h).key_id for h in announced.values()})
            except Exception:
                ids = ["?"]
            F.append(Finding("KEY_MISMATCH", "L1", "fail", f"the START marker announces device key {', '.join(ids)}, but no link carries a signature: the chain was rebuilt without signing, or the signatures were stripped (a recorder that announces a key signs every link)"))
        else:
            F.append(Finding("UNSIGNED", "L1", "info", "chain links carry no device signature: anyone holding the file could extend or rebuild the chain; only the witness can tell"))
        return
    unsigned_sessions: list[Segment] = []
    verified_by: dict[str, str] = {}  # session -> key id its links verify against (any source)
    claimed_by: dict[str, str] = {}  # session -> key id its links claim
    for s in segs:
        sig_links = [d for d in s.links if d.get("sig")]
        if not sig_links:
            ann_hex = announced.get(s.session_id)
            if ann_hex is None and len(set(announced.values())) == 1:
                ann_hex = next(iter(announced.values()))
            if trusted is not None:
                F.append(Finding("KEY_MISMATCH", "L1", "fail", f"session {s.session_id or '?'}: no link carries a signature, although a device key ({trusted.key_id}) was supplied", s.links[0]["recv_time"], s.links[-1]["recv_time"]))
            elif ann_hex:
                try:
                    ann_id = Verifier.from_hex(ann_hex).key_id
                except Exception:
                    ann_id = "?"
                F.append(Finding("KEY_MISMATCH", "L1", "fail", f"session {s.session_id or '?'}: no link carries a signature, although the bag's START marker announces device key {ann_id}: this session was not produced by the recorder that announced the key (anyone can write an unsigned chain)", s.links[0]["recv_time"], s.links[-1]["recv_time"]))
            else:
                unsigned_sessions.append(s)
                F.append(Finding("UNSIGNED", "L1", "info", f"session {s.session_id or '?'}: links carry no device signature"))
            continue
        if len(sig_links) != len(s.links):
            F.append(Finding("SIGNATURE_PARTIAL", "L1", "fail", f"session {s.session_id or '?'}: {len(s.links) - len(sig_links)} of {len(s.links)} links are unsigned while the rest are signed"))
        kids = {d.get("key_id") for d in sig_links}
        if len(kids) > 1:
            F.append(Finding("KEY_CHANGED", "L1", "fail", f"session {s.session_id or '?'}: links are signed by {len(kids)} different keys ({', '.join(sorted(k for k in kids if k))})"))
        kid = sorted(kids)[0] or "?"
        claimed_by[s.session_id] = kid
        ann_hex = announced.get(s.session_id)
        if ann_hex is None and len(set(announced.values())) == 1:  # one key announced for the whole bag
            ann_hex = next(iter(announced.values()))
        verifier = None
        source = None
        if trusted is not None:
            if trusted.key_id in kids:
                verifier, source = trusted, ("the key file found next to the log" if trusted_from_log else "the supplied public key")
            else:
                F.append(Finding("KEY_MISMATCH", "L1", "fail", f"session {s.session_id or '?'}: links are signed by key {kid} but {kname} is {trusted.key_id}: this chain was not produced by the expected device key", s.links[0]["recv_time"], s.links[-1]["recv_time"]))
                continue
        elif ann_hex:
            try:
                v = Verifier.from_hex(ann_hex)
                if v.key_id in kids:
                    verifier, source = v, "the key announced in the bag's START marker"
                else:
                    F.append(Finding("KEY_MISMATCH", "L1", "fail", f"session {s.session_id or '?'}: links are signed by key {kid} but the START marker announces key {v.key_id}"))
                    continue
            except Exception as e:
                F.append(Finding("PUBKEY_UNREADABLE", "L1", "warn", f"session {s.session_id or '?'}: the announced device key does not parse: {e}"))
        if verifier is None:
            F.append(Finding("SIGNED_UNVERIFIED", "L1", "warn", f"session {s.session_id or '?'}: {len(sig_links)} links signed by key {kid}, but no public key is available (none announced in the bag, none supplied with --pubkey); signatures not checked"))
            continue
        bad = [d for d in sig_links if not verifier.verify_link(d["link"], d["sig"])]
        if not bad:
            verified_by[s.session_id] = verifier.key_id
        if bad:
            F.append(Finding("SIGNATURE_INVALID", "L1", "fail", f"session {s.session_id or '?'}: {len(bad)} of {len(sig_links)} link signatures do not verify against {source} (first at {fmt_rel(bad[0]['recv_time'], start)})", bad[0]["recv_time"], bad[-1]["recv_time"]))
        elif trusted_from_log and verifier is trusted:
            F.append(Finding("SIGNED_ANNOUNCED", "L1", "info", f"session {s.session_id or '?'}: all {len(sig_links)} links verify against key {kid} from the key file found next to the log; whoever handed over the log supplied that file, so this only shows the chain is self-consistent: give the device's public key from a source the log's holder does not control (--pubkey) to confirm it"))
        elif source.startswith("the supplied"):
            F.append(Finding("SIGNED_TRUSTED", "L1", "info", f"session {s.session_id or '?'}: all {len(sig_links)} links signed by device key {kid}{verifier.label}, verified against the supplied public key"))
        else:
            F.append(Finding("SIGNED_ANNOUNCED", "L1", "info", f"session {s.session_id or '?'}: all {len(sig_links)} links verify against key {kid} announced inside the bag; a rebuilt chain could announce its own key, so supply the device's public key (--pubkey) or a witness to confirm it"))
    # One recorder keeps its key across restarts. A session that is unsigned next to a signed one, or signed by another
    # key, was written by someone else: the cheapest way to hide a cut is to rebuild everything after it as a "new
    # session" that needs no key, or one that announces its own. The single-session rule (KEY_CHANGED) must reach
    # across sessions too.
    signed_sessions = [s for s in segs if any(d.get("sig") for d in s.links)]
    if unsigned_sessions and signed_sessions:
        for s in unsigned_sessions:
            other = signed_sessions[0]
            F.append(
                Finding(
                    "SIGNATURE_PARTIAL",
                    "L1",
                    "fail",
                    f"session {s.session_id or '?'} ({fmt_rel(s.links[0]['recv_time'], start)} to {fmt_rel(s.links[-1]['recv_time'], start)}) carries no signatures while session {other.session_id or '?'} is signed by key {verified_by.get(other.session_id) or next((d.get('key_id') for d in other.links if d.get('sig')), '?')}: "
                    "one recorder keeps its key across restarts, and anyone can write an unsigned chain, so this session was not produced by the recorder that signed the other",
                    s.links[0]["recv_time"],
                    s.links[-1]["recv_time"],
                )
            )
    by_session = {**claimed_by, **verified_by}  # a verified key over a claimed one; a claim of a different key is already a second key
    if len(set(by_session.values())) > 1:
        F.append(
            Finding(
                "KEY_CHANGED",
                "L1",
                "fail",
                "the sessions in this log are signed by different device keys ("
                + ", ".join(f"{sid or '?'}: {k}" for sid, k in by_session.items())
                + "): one recorder keeps its key across restarts; a session rebuilt by someone else can announce its own key in a planted START marker",
            )
        )


def _placed_before(s: Segment, first: int, at: int) -> dict[int, int]:
    """seq -> file time, for the links before the session's first message that is in the file. Counted back from that message
    by the signed times; a step back of the recorder's clock counts as no time."""
    out, later = {}, None
    for d in reversed(s.links):
        if d["seq"] > first:
            continue
        if later is not None:
            at -= max(0, later - d["recv_time"])
            out[d["seq"]] = at
        later = d["recv_time"]
    return out


def verify_chain(log: LogFile, witness: dict | None, trusted_pub: str | None = None, tsa_cert=None, operator_patterns: list[str] | None = None, witness_from_log: bool = False, pubkey_from_log: bool = False) -> ChainResult:
    r = ChainResult()
    F = r.findings
    start = log.start
    operator_patterns = [p.lower() for p in (operator_patterns or DEFAULT_OPERATOR_PATTERNS)]
    moved_msgs: list[tuple[Msg, int]] = []
    chain_msgs = log.by_topic(CHAIN_TOPIC)
    if not chain_msgs:
        F.append(Finding("CHAIN_ABSENT", "L1", "info", f"no {CHAIN_TOPIC} channel: edits and deletions cannot be checked from this file"))
        heads = [e for e in (witness or {}).get("entries", []) if "seq" in e and "link" in e]
        if heads:  # a witness is a claim that a chain existed; a file with none is not simply "not assessable"
            r.present = True
            F.append(Finding("WITNESS_WITHOUT_CHAIN", "L1", "fail", f"a witness holds {len(heads)} chain head(s) for this log, but the file has no {CHAIN_TOPIC} channel: the chain was removed from the file, or this witness belongs to another recording"))
        return r
    r.present = True

    links: list[dict] = []
    bad = 0
    for m in chain_msgs:
        d = m.body()
        if not isinstance(d, dict) or any(k not in d for k in LINK_KEYS):
            bad += 1
            continue
        try:
            d["seq"] = int(d["seq"])
            d["recv_time"] = int(d["recv_time"])
            d["session_id"] = str(d.get("session_id") or "")
        except Exception:
            bad += 1
            continue
        links.append(d)
    if bad:
        F.append(Finding("CHAIN_MALFORMED", "L1", "fail", f"{bad} chain message(s) could not be parsed as links"))
    if not links:
        return r

    # Split into sessions (segments), each ordered by seq, segments ordered by first recv_time.
    by_sid: dict[str, list[dict]] = defaultdict(list)
    for d in links:
        by_sid[d["session_id"]].append(d)
    segs = [Segment(sid, sorted(ls, key=lambda d: d["seq"])) for sid, ls in by_sid.items()]
    segs.sort(key=lambda s: min(d["recv_time"] for d in s.links))
    r.segments = segs
    r.links = [d for s in segs for d in s.links]
    if _missing_before(segs[0])[1]:
        r.open_points.append("the beginning is not in the file")
    if len(segs) > 1:
        F.append(Finding("CHAIN_RESTART", "L1", "info", f"{len(segs)} recorder sessions in this log (" + ", ".join(f"{s.session_id or '?'} from {fmt_rel(s.links[0]['recv_time'], start)}" for s in segs) + "); each chain is checked on its own"))

    # 1. Each chain must be continuous and self-consistent; the recorder's clock must not run backwards.
    breaks = jumps = 0
    jumped: set[str] = set()  # sessions whose recorder clock stepped back: its times are not a frame to judge the bag's by
    for k, s in enumerate(segs):
        prev_seq, prev_link, prev_recv = 0, GENESIS, None
        first = s.links[0]
        if k > 0 and first["seq"] > segs[k - 1].links[-1]["seq"]:
            # A restarted recorder counts from 1 again; the bag may miss its first few links while it discovers the
            # new publisher, so a later session can begin a little above 1. It cannot begin above where the session
            # before it stopped: that is one chain whose session id was changed part-way, the cheapest way to hide
            # a cut in the middle of a log, since each session is otherwise checked on its own. seq is inside the
            # link hash, so a forger without the key cannot renumber to get past this.
            prev_seq, prev_link = first["seq"] - 1, first["prev"]
            breaks += 1
            F.append(
                Finding(
                    "CHAIN_BROKEN",
                    "L1",
                    "fail",
                    f"session {s.session_id or '?'} begins at link {first['seq']} ({fmt_rel(first['recv_time'], start)}), above link {segs[k - 1].links[-1]['seq']} where the session before it stopped; "
                    "a restarted recorder counts from 1 again, so this is one chain whose session id was changed part-way, which can hide a cut",
                    first["recv_time"],
                    first["recv_time"],
                )
            )
        elif k > 0 and _missing_before(s)[1]:  # the bag was running: it can miss the first moments of a new recorder, not minutes
            prev_seq, prev_link = first["seq"] - 1, first["prev"]
            breaks += 1
            F.append(
                Finding(
                    "CHAIN_BROKEN",
                    "L1",
                    "fail",
                    f"session {s.session_id or '?'} began in the middle of this file, and its links 1-{first['seq'] - 1} are not in it: more than a bag misses while it finds a restarted recorder. "
                    "Either they were removed, or the bag lost them (a stalled disk, a very slow start)",
                    first["recv_time"],
                    first["recv_time"],
                )
            )
        elif first["seq"] > 1:  # a bag started after the sidecar (the usual case with `ros2 bag record`) begins mid-chain
            prev_seq, prev_link = first["seq"] - 1, first["prev"]
            F.append(
                Finding(
                    "CHAIN_STARTS_LATE",
                    "L1",
                    "warn",
                    f"session {s.session_id or '?'}: the file begins at link {first['seq']} ({fmt_rel(first['recv_time'], start)}); links 1-{first['seq'] - 1} are not in it. "
                    "A bag that started after the recorder looks the same as a file whose beginning was removed; the file alone cannot tell which",
                    first["recv_time"],
                    first["recv_time"],
                )
            )
        for d in s.links:
            problems = []
            if d["seq"] != prev_seq + 1:
                problems.append(f"link sequence jumps from {prev_seq} to {d['seq']} ({d['seq'] - prev_seq - 1} link(s) removed)")
            if d["prev"] != prev_link:
                problems.append(f"link {d['seq']} does not reference the previous link")
            try:
                expect = link_hash(d["prev"], d["msg_sha256"], d["seq"], d["recv_time"], d["topic"])
            except Exception:
                expect = None
            if expect != d["link"]:
                problems.append(f"link {d['seq']} hash does not match its contents")
            if problems:
                breaks += 1
                if breaks <= 5:
                    F.append(Finding("CHAIN_BROKEN", "L1", "fail", "; ".join(problems) + f" at {fmt_rel(d['recv_time'], start)}" + (f" (session {s.session_id})" if len(segs) > 1 else ""), d["recv_time"], d["recv_time"]))
            if prev_recv is not None and d["recv_time"] < prev_recv - ORDER_TOLERANCE:
                jumps += 1
                jumped.add(s.session_id)
                if jumps <= 3:
                    F.append(Finding("TIME_JUMP", "L1", "warn", f"recorder clock stepped back {(prev_recv - d['recv_time']) / NS:.1f} s at link {d['seq']} (recorder time {fmt_rel(d['recv_time'], start)}); timestamps after this point cannot be taken at face value", d["recv_time"], prev_recv))
            prev_seq, prev_link, prev_recv = d["seq"], d["link"], d["recv_time"]
    if breaks > 5:
        F.append(Finding("CHAIN_BROKEN", "L1", "fail", f"... and {breaks - 5} more chain break(s)"))
    if jumps > 3:
        F.append(Finding("TIME_JUMP", "L1", "warn", f"... and {jumps - 3} more backwards clock step(s)"))
    last = segs[-1].last
    r.last_seq, r.last_link, r.last_time = last["seq"], last["link"], last["recv_time"]

    # 1b. Device signatures on the links.
    verify_signatures(log, segs, trusted_pub, F, start, pubkey_from_log)

    # 2. Every link must match a message in the file, byte for byte. Pairing is by content hash.
    #    Identical messages (a stopped robot publishes thousands of all-zero commands) share a hash, so:
    #    phase 1 pairs every hash that is unique on both sides; phase 2 places the duplicates inside the
    #    time window their already-paired neighbours in the chain define.
    pool: dict[str, list[Msg]] = defaultdict(list)
    for m in log.payload():  # already in log_time order
        pool[m.hash].append(m)
    link_count: Counter = Counter(d["msg_sha256"] for d in r.links)
    taken: set[int] = set()
    cursor: dict[str, int] = defaultdict(int)  # per hash: everything before this index in pool[hash] is already taken
    missing: list[dict] = []
    order_viol = 0
    max_skew = 0
    shifts: list[int] = []  # file time minus signed time, every message
    all_offsets: list[int] = []  # log_time - recv_time over every paired link: how the recorder's clock maps onto the bag's
    start_at: dict[str, int] = {}
    for m in log.by_topic(SESSION_TOPIC):
        d = m.body()
        if isinstance(d, dict) and d.get("event") == "START" and d.get("session_id"):
            start_at.setdefault(d["session_id"], m.log_time)
    for k, s in enumerate(segs):
        # a session that starts mid-file (a restarted recorder) holds nothing before its own START marker; the
        # first session's START may reach a bag late (it is latched), so it sets no floor
        floor = start_at.get(s.session_id) if k > 0 else None
        n = len(s.links)
        times: list[int | None] = [None] * n
        paired: list[Msg | None] = [None] * n
        # phase 1: unambiguous
        for i, d in enumerate(s.links):
            cands = pool.get(d["msg_sha256"])
            if cands and len(cands) == 1 and link_count[d["msg_sha256"]] == 1:
                m = cands[0]
                if id(m) not in taken:
                    taken.add(id(m))
                    times[i] = m.log_time
                    paired[i] = m
        # phase 2: duplicates, bounded by the nearest anchored neighbours. Before the first anchor or after the
        # last one there is no neighbour on that side, so the bound comes from the recorder's own clock: a link
        # recorded k seconds before its anchor was received about k seconds before it, within ANCHOR_TOLERANCE.
        # Without that, a restarted sidecar's first links pair with identical messages from before it started.
        next_anchor: list[int | None] = [None] * n
        next_anchor_recv: list[int | None] = [None] * n
        nxt = nxt_recv = None
        for i in range(n - 1, -1, -1):
            if times[i] is not None:
                nxt, nxt_recv = times[i], s.links[i]["recv_time"]
            next_anchor[i], next_anchor_recv[i] = nxt, nxt_recv
        prev_anchor = prev_anchor_recv = None
        for i, d in enumerate(s.links):
            if times[i] is not None:
                prev_anchor, prev_anchor_recv = times[i], d["recv_time"]
                continue
            # pool[hash] is in log_time order and links come in seq order, so a cursor past the taken
            # prefix keeps a parked robot's 40,000 identical messages linear instead of quadratic
            h = d["msg_sha256"]
            lst = pool.get(h, [])
            c = cursor[h]
            while c < len(lst) and id(lst[c]) in taken:
                c += 1
            cursor[h] = c
            if c >= len(lst):
                missing.append(d)
                continue
            if prev_anchor is not None:
                lo = prev_anchor - ORDER_TOLERANCE
            elif next_anchor[i] is not None:
                lo = next_anchor[i] - (next_anchor_recv[i] - d["recv_time"]) - ANCHOR_TOLERANCE
            else:
                lo = start - ORDER_TOLERANCE
            if floor is not None:
                lo = max(lo, floor - START_JITTER)
            if next_anchor[i] is not None:
                hi = next_anchor[i] + ORDER_TOLERANCE
            elif prev_anchor is not None:
                hi = prev_anchor + (d["recv_time"] - prev_anchor_recv) + ANCHOR_TOLERANCE
            else:
                hi = log.end + ORDER_TOLERANCE
            # Before the first anchor nothing below bounds the window tightly, and identical copies recorded before
            # this session subscribed to the topic sit inside it, so take the copy nearest where the recorder's own
            # clock places the link. Everywhere else the first untaken copy in the window is the right one.
            expected = next_anchor[i] - (next_anchor_recv[i] - d["recv_time"]) if prev_anchor is None and next_anchor[i] is not None else None
            m = None
            for j in range(c, len(lst)):
                mj = lst[j]
                if id(mj) in taken:
                    continue
                if mj.log_time > hi:
                    break
                if mj.log_time >= lo:
                    if expected is None:
                        m = mj
                        break
                    if m is None or abs(mj.log_time - expected) < abs(m.log_time - expected):
                        m = mj
            if m is None:  # nothing in the window (bag and recorder order disagree): nearest by recorder time
                m = min((x for x in lst[c:] if id(x) not in taken), key=lambda x: abs(x.log_time - d["recv_time"]))
            taken.add(id(m))
            times[i] = m.log_time
            paired[i] = m
            prev_anchor, prev_anchor_recv = m.log_time, d["recv_time"]
        prev_t = None
        offsets: list[int] = []
        for i, d in enumerate(s.links):
            t = times[i]
            if t is None:
                continue
            r.matched_time[(s.session_id, d["seq"])] = t
            offsets.append(t - d["recv_time"])
            if prev_t is not None and t < prev_t - ORDER_TOLERANCE:
                order_viol += 1
            prev_t = max(prev_t or t, t)
            max_skew = max(max_skew, abs(t - d["recv_time"]))
        # 2b. Signed time. The link's recv_time is signed; the bag's log_time is not. Both clocks sit on the
        #     same robot, so log_time - recv_time is one near-constant offset per session; the signed time of
        #     a message is recv_time + that offset. A message whose log_time sits elsewhere was moved in bag
        #     time (or the bag clock stepped on its own). The checks that build timelines read signed time.
        #     A session whose recorder clock stepped back (TIME_JUMP) gives no usable frame: bag time is kept
        #     there, and the step itself is already on the report. A forger cannot manufacture that step.
        #     A session whose recorder clock stepped (TIME_JUMP) has one offset per stretch between steps instead:
        #     a step shows in the signed clock as a jump while the bag clock runs on smoothly, which nobody without
        #     the device key can manufacture; a moved message shows the other way round (bag time jumps, signed time
        #     runs on), so it still disagrees with the stretch it sits in.
        if offsets:
            all_offsets.extend(offsets)
            shifts.extend(offsets)
            idx = [i for i in range(n) if paired[i] is not None]  # seq order
            runs: list[list[int]] = [idx]
            if s.session_id in jumped:
                runs = [[idx[0]]]
                for a, b in zip(idx, idx[1:]):
                    dlog = paired[b].log_time - paired[a].log_time
                    drecv = s.links[b]["recv_time"] - s.links[a]["recv_time"]
                    if drecv < -ORDER_TOLERANCE or (abs(dlog) <= MOVE_TOLERANCE and abs(drecv - dlog) > MOVE_TOLERANCE):
                        runs.append([b])  # the recorder's clock stepped here
                    else:
                        runs[-1].append(b)
            for run in runs:
                offs = sorted(paired[i].log_time - s.links[i]["recv_time"] for i in run)
                offset = offs[len(offs) // 2]
                for i in run:
                    m = paired[i]
                    st = s.links[i]["recv_time"] + offset
                    r.signed_time[id(m)] = st
                    if abs(m.log_time - st) > MOVE_TOLERANCE:
                        moved_msgs.append((m, m.log_time - st))
    if shifts and abs(shift := sorted(shifts)[len(shifts) // 2]) > SKEW_TOLERANCE:
        r.open_points.append("the file's times are not the signed ones")
        a, b = r.links[0]["recv_time"], r.last_time
        F.append(Finding("TIMES_SHIFTED", "L1", "warn", f"all times in the file are {fmt_dur(abs(shift))} {'later' if shift > 0 else 'earlier'} than the recorder's signed ones, which run from {fmt_abs(a)} to {fmt_abs(b)}. "
                         "Go by the signed ones for the date and the hour. Either two computers with different clocks recorded this, or one of them ran on simulated time, or the times in the file were changed"))
    r.matched_ids = set(taken)
    r.chained_topics = {d["topic"] for d in r.links}
    uncovered = [m for ms in pool.values() for m in ms if id(m) not in taken]
    uncovered.sort(key=lambda m: m.log_time)
    if order_viol:
        F.append(Finding("TIME_ORDER", "L1", "warn", f"{order_viol} message(s) carry a log time earlier than messages chained before them (bag order and recorder order disagree by more than {ORDER_TOLERANCE / NS:.0f} s)"))
    if max_skew > SKEW_TOLERANCE:
        F.append(Finding("CLOCK_SKEW", "L1", "warn", f"recorder clock and bag clock differ by up to {max_skew / NS:.1f} s"))
    if moved_msgs:
        r.moved = len(moved_msgs)
        by_topic_m: dict[str, list[int]] = defaultdict(list)
        worst = 0
        for m, delta in moved_msgs:
            by_topic_m[m.topic].append(m.log_time)
            worst = max(worst, abs(delta))
        decisive = [t for t in by_topic_m if t in (CONTROL_TOPIC, SESSION_TOPIC) or any(fnmatch.fnmatch(t.lower(), p) for p in operator_patterns)]
        # A moved message is a moved message: a bag clock that steps on its own moves every topic at once (control
        # reports included); one incident event moved into the human stretch is as misleading as a moved handover.
        F.append(
            Finding(
                "TIME_MOVED",
                "L1",
                "fail",
                f"{len(moved_msgs)} message(s) carry a bag log time that disagrees with the signed recorder time by up to {worst / NS:.1f} s ("
                + "; ".join(f"{len(ts)} on {t}, {_span(ts, start)}" for t, ts in sorted(by_topic_m.items()))
                + "): the times in the file were changed after recording, or the bag's clock stepped on its own, or one of the two ran on simulated time (use_sim_time) and the other didn't; the control and completeness timelines use the signed times"
                + (", so what the file says about who was in control cannot be read as written" if decisive else "; what the file shows at those times cannot be read as written"),
                min(min(ts) for ts in by_topic_m.values()),
                max(max(ts) for ts in by_topic_m.values()),
            )
        )

    # 3. A link with no message. In order: chained before the bag held anything from this session (the bag
    #    started late: flagged, not decided); an unchained message on the same topic in the same window (an
    #    edit); chained just before the bag's first message on that topic (the bag subscribed a moment late:
    #    flagged); otherwise the message was deleted. The "late" cases are judged against the whole session,
    #    not per topic: deleting every message on one topic must not look like a late subscription.
    unc_by_topic: dict[str, list[Msg]] = defaultdict(list)
    for m in uncovered:
        unc_by_topic[m.topic].append(m)
    consumed: set[int] = set()
    edited: list[tuple[dict, Msg]] = []
    deleted: list[dict] = []
    before_start: list[dict] = []
    late_sub: list[dict] = []
    first_seq: dict[str, int] = {}  # session -> lowest seq whose message is in the file, any topic
    first_recv: dict[tuple[str, str], int] = {}  # (session, topic) -> recorder time of the first link on that topic whose message is in the file
    for s in segs:
        for d in s.links:  # in seq order
            if (s.session_id, d["seq"]) in r.matched_time:
                first_seq.setdefault(s.session_id, d["seq"])
                first_recv.setdefault((s.session_id, d["topic"]), d["recv_time"])
    # When was the bag running already? From its first message that isn't a session marker (those are latched, and reach a bag late).
    running = min((r.signed_time.get(id(m), m.log_time) for m in log.messages if m.topic not in (SESSION_TOPIC, CHAIN_TOPIC)), default=start)
    for s in segs:
        matched_seqs = sorted(seq for (sid, seq) in r.matched_time if sid == s.session_id)
        placed = _placed_before(s, matched_seqs[0], r.matched_time[(s.session_id, matched_seqs[0])]) if matched_seqs else {}
        for d in missing:
            if d["session_id"] != s.session_id:
                continue
            i = bisect.bisect_left(matched_seqs, d["seq"])
            t_lo = r.matched_time[(s.session_id, matched_seqs[i - 1])] if i > 0 else start
            t_hi = r.matched_time[(s.session_id, matched_seqs[i])] if i < len(matched_seqs) else log.end
            cand = None
            for m in unc_by_topic.get(d["topic"], []):
                if id(m) in consumed:
                    continue
                if t_lo - ORDER_TOLERANCE <= m.log_time <= t_hi + ORDER_TOLERANCE:
                    cand = m
                    break
            if cand is not None:
                consumed.add(id(cand))
                edited.append((d, cand))
                continue
            fs = first_seq.get(s.session_id)
            if fs is not None and d["seq"] < fs and placed.get(d["seq"], running) <= running + DISCOVERY_TOLERANCE:
                before_start.append(d)
                continue
            fr = first_recv.get((s.session_id, d["topic"]))
            if fr is not None and d["recv_time"] < fr and fr - d["recv_time"] <= DISCOVERY_TOLERANCE:
                late_sub.append(d)
            else:
                deleted.append(d)
    unchained = [m for m in uncovered if id(m) not in consumed]
    # The first links of a restarted recorder may be missing, but the bag was running, so their messages must be here.
    for before, s in zip(segs, segs[1:]):
        n = s.links[0]["seq"] - 1
        ends = [t for (sid, _), t in r.matched_time.items() if sid == before.session_id]
        begins = [t for (sid, _), t in r.matched_time.items() if sid == s.session_id]
        if n and ends and begins:
            # The count below can be filled up with messages from the recorder's down time, and its start marker has no link: numbers alone can't settle it.
            r.open_points.append(f"the first {n} link(s) of the recorder restarted before {fmt_rel(min(begins), start)} are not in the file")
            here = sum(1 for m in unchained if max(ends) - ORDER_TOLERANCE <= m.log_time <= min(begins) + ORDER_TOLERANCE)
            if here < 0.9 * n - 5:
                F.append(Finding("MESSAGE_MISSING", "L1", "fail", f"session {s.session_id or '?'} numbered {n} message(s) before its first link in this file, and only {here} message(s) without a link are here from that time: the others were deleted, or never recorded by the bag", max(ends), min(begins)))
    if before_start and before_start[0]["session_id"] == segs[0].session_id and "the beginning is not in the file" not in r.open_points:
        t0 = next(d["recv_time"] for d in segs[0].links if d["seq"] == first_seq[segs[0].session_id])
        if len(before_start) > sum(1 for d in segs[0].links if 0 <= d["recv_time"] - t0 <= LATE_START):
            r.open_points.append("the beginning is not in the file")

    by_topic: dict[str, list] = defaultdict(list)
    for d, m in edited:
        by_topic[d["topic"]].append(m.log_time)
    for topic, ts in by_topic.items():
        F.append(Finding("MESSAGE_EDITED", "L1", "fail", f"{len(ts)} message(s) on {topic} differ from what the chain recorded when they were logged (edited after the fact) ({_span(ts, start)})", min(ts), max(ts)))
    by_topic = defaultdict(list)
    for d in deleted:
        by_topic[d["topic"]].append(d["recv_time"])
    for topic, ts in by_topic.items():
        F.append(Finding("MESSAGE_MISSING", "L1", "fail", f"{len(ts)} message(s) on {topic} are recorded in the chain but are not in the file (deleted, or never recorded by the bag) ({_span(ts, start)})", min(ts), max(ts)))
    by_topic = defaultdict(list)
    for d in before_start:
        by_topic[d["topic"]].append(d["recv_time"])
    for topic, ts in by_topic.items():
        F.append(
            Finding(
                "MESSAGE_BEFORE_START",
                "L1",
                "warn",
                f"{len(ts)} message(s) on {topic} were chained before the first message the file holds from this session ({_span(ts, start)}): "
                "the bag had not started yet, or the beginning of the file was removed; the file alone cannot tell which",
                min(ts),
                max(ts),
            )
        )
    by_topic = defaultdict(list)
    for d in late_sub:
        by_topic[d["topic"]].append(d["recv_time"])
    for topic, ts in by_topic.items():
        F.append(
            Finding(
                "MESSAGE_BEFORE_START",
                "L1",
                "warn",
                f"{len(ts)} message(s) on {topic} were chained within {DISCOVERY_TOLERANCE / NS:.0f} s before the first message the file holds on that topic ({_span(ts, start)}): "
                "the bag subscribed to the topic a moment late (rosbag2 discovers topics after they appear), or the first message(s) on it were removed",
                min(ts),
                max(ts),
            )
        )

    # Unchained messages. Inside the stretch a chain covers a topic (bag time of the session's first matched message
    # on that topic to the session's last matched message on any topic), the chain node was subscribed to it and saw
    # every message, so a control report or session marker without a link there was added afterwards, or the chain
    # node never saw it: either way the control timeline cannot be read as written. The stretch runs to the end of
    # the session, not to the last chained message on the topic: a mode source that stops reporting does not
    # unsubscribe the chain node, so reports planted after the last real one are inserted all the same. Outside
    # that stretch (before the chain node had subscribed to the topic, after the session stopped, between two
    # sessions) the file alone cannot say, so it is a warning.
    topic_of = {(d["session_id"], d["seq"]): d["topic"] for d in r.links}
    per_topic: dict[tuple[str, str], list[int]] = defaultdict(list)
    session_end: dict[str, int] = {}
    for key, t in r.matched_time.items():
        per_topic[(key[0], topic_of.get(key, ""))].append(t)
        session_end[key[0]] = max(session_end.get(key[0], t), t)
    covered: dict[str, list[tuple[int, int]]] = defaultdict(list)
    for (sid, topic), ts in per_topic.items():
        covered[topic].append((min(ts), session_end[sid]))
    earliest_matched = min(r.matched_time.values()) if r.matched_time else log.end
    restart_starts = [start_at[s.session_id] for s in segs[1:] if s.session_id in start_at]
    counts: dict[str, int] = defaultdict(int)
    inserted: dict[str, list[int]] = defaultdict(list)
    latched = 0
    restart_markers = 0
    r.unlinked_ids = {id(m) for m in unchained if any(lo < m.log_time < hi for lo, hi in covered.get(m.topic, []))}
    for m in unchained:
        if m.topic == SESSION_TOPIC and m.log_time <= earliest_matched + ORDER_TOLERANCE:
            latched += 1  # START / CRASH_NOTE are latched: a bag that starts late still receives them, without their links
            continue
        if m.topic == SESSION_TOPIC and any(f - ORDER_TOLERANCE <= m.log_time <= f + ORDER_TOLERANCE for f in restart_starts):
            restart_markers += 1  # a restarted recorder publishes CRASH_NOTE and START before it chains its own session topic
            continue
        if m.topic in (CONTROL_TOPIC, SESSION_TOPIC, SOURCES_TOPIC) and id(m) in r.unlinked_ids:
            inserted[m.topic].append(m.log_time)
            continue
        counts[m.topic] += 1
    if latched:
        F.append(Finding("MESSAGE_UNCHAINED", "L1", "info", f"{latched} session marker(s) at the start of the file have no chain link in it (latched markers reach a bag that started after the recorder; their links came earlier)"))
    if restart_markers:
        F.append(Finding("MESSAGE_UNCHAINED", "L1", "info", f"{restart_markers} session marker(s) where a recorder session restarts have no chain link (a restarted recorder publishes CRASH_NOTE and START before it chains its own session topic)"))
    for topic, ts in inserted.items():
        F.append(
            Finding(
                "MESSAGE_UNCHAINED",
                "L1",
                "fail",
                f"{len(ts)} message(s) on {topic} have no chain link although the chain was running then ({_span(ts, start)}): added after the fact, or never seen by the chain node; "
                + ("such a list is not used" if topic == SOURCES_TOPIC else "the control timeline cannot be read as written"),
                min(ts),
                max(ts),
            )
        )
    for topic, n in counts.items():
        sev = "info" if topic in NOT_EXPECTED_CHAINED else "warn"
        F.append(Finding("MESSAGE_UNCHAINED", "L1", sev, f"{n} message(s) on {topic} are not covered by the chain (added later, recorded while the chain node was down, or never chained)"))

    # 4. Outside witness: the only way to see a cut-off end or a rebuilt chain.
    if witness is None:
        F.append(Finding("UNWITNESSED", "L1", "warn", "no outside witness: the chain is intact, but cutting off the end of the log would not be detectable from the file alone"))
        return r
    r.witness_present = True
    r.witness_from_log = witness_from_log
    if witness_from_log:
        F.append(Finding("WITNESS_FROM_LOG", "L1", "warn", "the witness file was found next to the log, so it came from whoever handed over the log: it can show that something was cut or changed, but it cannot confirm that nothing was (its holder could trim it along with the log); "
                         "name it with --witness only if you got it from a party the log's holder does not control"))
    entries = sorted((e for e in witness.get("entries", []) if "seq" in e and "link" in e), key=lambda e: (str(e.get("session_id") or ""), int(e["seq"])))
    if not entries:
        F.append(Finding("WITNESS_EMPTY", "L1", "warn" if witness_from_log else "fail", "witness file has no entries" + ("" if witness_from_log else ": a witness you named that confirms nothing must not end in meets checks")))
        return r
    seg_by_sid = {s.session_id: s for s in segs}
    reported_trunc: set[str] = set()
    unknown_sessions: set[str] = set()
    unknown_heads: dict[str, list[dict]] = defaultdict(list)  # session the log does not have -> its witness entries
    heads_before: dict[str, int] = defaultdict(int)  # session -> witness heads older than the file's first link
    matched_any = False  # at least one entry belongs to a session this file has
    seq_index: dict[str, dict[int, dict]] = {}  # session -> seq -> link, built once; a 20,000-entry witness must not rebuild it per entry
    for e in entries:
        sid = str(e.get("session_id") or "")
        seq = int(e["seq"])
        seg = seg_by_sid.get(sid) if sid else (segs[0] if len(segs) == 1 else None)
        if seg is None:
            if sid and sid not in seg_by_sid:
                unknown_sessions.add(sid)
                unknown_heads[sid].append(e)
            else:
                F.append(Finding("WITNESS_AMBIGUOUS", "L1", "warn", f"witness entry seq {seq} names no session and the log has {len(segs)} sessions; cannot be matched"))
            continue
        matched_any = True
        by_seq = seq_index.get(seg.session_id)
        if by_seq is None:
            by_seq = seq_index[seg.session_id] = {d["seq"]: d for d in seg.links}
        d = by_seq.get(seq)
        if d is None:
            if seq < seg.links[0]["seq"]:
                heads_before[seg.session_id] += 1
                if seg is segs[0] and e.get("recv_time") is not None and seg.links[0]["recv_time"] - e["recv_time"] > LATE_START and "the beginning is not in the file" not in r.open_points:
                    r.open_points.append("the beginning is not in the file")
            elif seq > seg.last["seq"]:
                if seg.session_id not in reported_trunc:
                    reported_trunc.add(seg.session_id)
                    r.truncated = True
                    wt = e.get("recv_time")
                    where = "the end of the log was cut off" if seg is segs[-1] else f"messages at the end of session {seg.session_id or '?'} are missing"
                    F.append(
                        Finding(
                            "TRUNCATED",
                            "L1",
                            "fail",
                            f"the witness holds chain link {seq} (recorder time {fmt_rel(wt, start) if wt else '?'}, witnessed {e.get('witnessed_at', '?')}) "
                            f"but the file's chain ends at link {seg.last['seq']} ({fmt_rel(seg.last['recv_time'], start)}): {where}",
                            seg.last["recv_time"],
                            wt,
                        )
                    )
            else:
                F.append(Finding("WITNESS_MISMATCH", "L1", "fail", f"witness refers to link {seq}, which the file does not have"))
            continue
        if d["link"] != e["link"]:
            F.append(
                Finding(
                    "WITNESS_MISMATCH",
                    "L1",
                    "fail",
                    f"witness link {seq} ({fmt_rel(d['recv_time'], start)}) differs from the file's: the chain was rebuilt after it was witnessed (something before this point was changed or removed)",
                    d["recv_time"],
                    d["recv_time"],
                )
            )
            continue
        if e.get("key_id") and d.get("key_id") and e["key_id"] != d["key_id"]:
            F.append(Finding("WITNESS_KEY_MISMATCH", "L1", "fail", f"witness saw link {seq} signed by key {e['key_id']} but the file's link is signed by {d['key_id']}", d["recv_time"], d["recv_time"]))
            continue
        if seg is segs[-1] and (r.witnessed_through_seq is None or seq > r.witnessed_through_seq):
            r.witnessed_through_seq = seq
            r.witnessed_through_time = r.matched_time.get((seg.session_id, seq), d["recv_time"])
    # A witnessed session the log does not have. Where its heads fall tells what that means: inside this file's
    # span, the recorder was chaining a session while this bag was recording and the file holds none of it (its
    # links were removed); after the file ends, the recorder went on or restarted after the last message here, so
    # this file is not the end of the recording as far as the witness knows (the bag may have been stopped first,
    # or the file cut at the session boundary: the witness cannot confirm the end either way); before the file
    # begins, an earlier run (the usual case: a restart's witness directory still holds the dead session).
    srt = sorted(all_offsets)
    bag_offset = srt[len(srt) // 2] if srt else 0  # recorder time -> bag time
    for sid in sorted(unknown_sessions):
        placed = [int(e["recv_time"]) + bag_offset for e in unknown_heads[sid] if e.get("recv_time") is not None]
        inside = [t for t in placed if start + SKEW_TOLERANCE <= t <= log.end - SKEW_TOLERANCE]
        after = [t for t in placed if t > log.end - SKEW_TOLERANCE]
        if inside:
            F.append(
                Finding(
                    "WITNESS_SESSION_MISSING",
                    "L1",
                    "fail",
                    f"the witness holds {len(inside)} chain head(s) of session {sid} from {_span(inside, start)}, inside this file's span, but the file has no chain for that session: "
                    "the recorder was chaining it while this bag was recording, so its links were removed from the file (or this witness belongs to another robot's recording)",
                    min(inside),
                    max(inside),
                )
            )
        elif after:
            r.witness_later_session = True
            F.append(
                Finding(
                    "WITNESS_LATER_SESSION",
                    "L1",
                    "warn",
                    f"the witness holds {len(after)} chain head(s) of session {sid} from {_span(after, start)}, after this file ends: the recorder went on, or restarted, after the last message here; "
                    "the bag may have been stopped first, or the file was cut at the session boundary, and the witness cannot confirm which, so it does not confirm where this recording ends",
                    min(after),
                    max(after),
                )
            )
        else:
            F.append(Finding("WITNESS_OTHER_SESSION", "L1", "info", f"witness has entries for session {sid}, which is not in this log (an earlier run, or another bag)"))
    for sid, n in sorted(heads_before.items()):
        F.append(Finding("WITNESS_BEFORE_START", "L1", "info", f"witness holds {n} head(s) from before the file begins (session {sid or '?'}); they cannot be checked against this file"))

    # 5. RFC 3161 receipts on the heads: the only part of a witness a third party vouches for.
    n_rcpt = valid = invalid = unverified = failed_requests = 0
    best: tuple[int, ReceiptResult, dict] | None = None  # the latest valid receipt in the last session
    for e in entries:
        rc = e.get("rfc3161")
        if not isinstance(rc, dict):
            continue
        if not rc.get("tsr_der_hex"):
            failed_requests += 1  # the recorder asked and got an error; it wrote that down
            continue
        n_rcpt += 1
        sid = str(e.get("session_id") or "")
        seq = int(e["seq"])
        try:
            res = verify_receipt(bytes.fromhex(str(rc["tsr_der_hex"])), str(e["link"]), tsa_cert)
        except Exception as ex:
            res = ReceiptResult("invalid", f"receipt unreadable: {ex}")
        r.receipts.append({"session_id": sid, "seq": seq, "tsa_url": rc.get("tsa", ""), **res.to_dict()})
        if res.status == "valid":
            valid += 1
            if (not sid or sid == segs[-1].session_id) and (best is None or seq > best[0]):
                best = (seq, res, e)
        elif res.status == "unverified":
            unverified += 1
        else:
            invalid += 1
            F.append(Finding("RECEIPT_INVALID", "L1", "fail", f"witness head link {seq} (session {sid or '?'}): its RFC 3161 receipt does not verify: {res.reason}", e.get("recv_time"), e.get("recv_time")))
    if n_rcpt == 0:
        F.append(
            Finding(
                "RECEIPT_ABSENT",
                "L1",
                "info",
                "witness heads carry no RFC 3161 receipt: this witness is the recorder's own file unless its heads left the robot some other way"
                + (f" ({failed_requests} head(s) record a failed receipt request)" if failed_requests else ""),
            )
        )
    else:
        if best is not None:
            seq, res, e = best
            seg = seg_by_sid.get(str(e.get("session_id") or "")) or segs[-1]
            seqs = [d["seq"] for d in seg.links]
            where = "that link is in this file" if seq in seqs else ("that link is past this file's end" if seq > seqs[-1] else "that link is from before this file begins")
            F.append(
                Finding(
                    "RECEIPT_VALID",
                    "L1",
                    "info",
                    f"{valid} of {n_rcpt} witness head(s) carry a valid RFC 3161 receipt from {res.tsa or 'an unnamed TSA'}; the chain through link {seq} "
                    f"(recorder time {fmt_rel(e.get('recv_time'), start) if e.get('recv_time') else '?'}) existed at {res.gen_time.strftime('%Y-%m-%dT%H:%M:%SZ') if res.gen_time else '?'} by that authority's clock; {where}"
                    + (" (checked against the supplied certificate)" if res.cert_source == "supplied" else ""),
                    e.get("recv_time"),
                    e.get("recv_time"),
                )
            )
            late = int(res.gen_time.timestamp()) * NS - int(e["recv_time"]) if res.gen_time and e.get("recv_time") is not None else 0
            if abs(late) > LATE_RECEIPT:
                F.append(
                    Finding(
                        "RECEIPT_LATE" if late > 0 else "RECEIPT_EARLY",
                        "L1",
                        "warn",
                        f"the receipt for chain link {seq} was given {fmt_dur(abs(late))} {'after' if late > 0 else 'before'} the time the recorder signed for that link. "
                        + ("It shows that the chain existed by then, not that it was written while the robot drove: whoever holds the device key had that long to make another one. Stamping a log afterwards, or a robot without a network, looks the same" if late > 0 else "The recorder's clock was ahead, or its times were made up"),
                        e.get("recv_time"),
                        e.get("recv_time"),
                    )
                )
        elif valid:
            F.append(Finding("RECEIPT_VALID", "L1", "info", f"{valid} of {n_rcpt} witness head(s) carry a valid RFC 3161 receipt, none of them for this file's last session"))
        if unverified:
            F.append(Finding("RECEIPT_UNVERIFIED", "L1", "warn", f"{unverified} of {n_rcpt} receipt(s) match their heads but carry no TSA certificate and none was supplied (--tsa-cert); their signatures were not checked"))
    if not matched_any:  # a witness that matches nothing: the wrong file, or the chain's session id was relabeled after it was witnessed
        F.append(
            Finding(
                "WITNESS_UNMATCHED",
                "L1",
                "fail",
                f"witness supplied, but none of its {len(entries)} entries belong to a session in this log (witness: {', '.join(sorted(unknown_sessions)) or '?'}; log: {', '.join(s.session_id or '?' for s in segs)}): "
                "the wrong witness, or the chain's session id was changed after it was witnessed; nothing in this file is confirmed by it",
            )
        )
    elif r.witnessed_through_seq is None and not r.truncated:
        F.append(Finding("UNWITNESSED", "L1", "warn", "witness supplied, but none of its entries match the last session in this log; the end cannot be confirmed"))
    elif r.witnessed_through_seq is not None and not r.truncated and r.witnessed_through_seq < r.last_seq:
        unseen = r.last_time - next(d["recv_time"] for d in segs[-1].links if d["seq"] == r.witnessed_through_seq)
        if unseen > UNSEEN_TAIL:
            r.open_points.append(f"no witness for the last {fmt_dur(unseen)}")
        F.append(
            Finding(
                "UNWITNESSED_TAIL",
                "L1",
                "warn" if unseen > UNSEEN_TAIL else "info",
                f"messages after {fmt_rel(r.witnessed_through_time, start)} (links {r.witnessed_through_seq + 1}-{r.last_seq}) are chained but no witness has seen them"
                + (": whoever holds the device key could have written them afterwards. A robot without a network looks the same" if unseen > UNSEEN_TAIL else ""),
                r.witnessed_through_time,
                r.last_time,
            )
        )
    return r
