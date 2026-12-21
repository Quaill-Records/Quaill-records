"""Fifth forgery pass: sessions and signatures as a hiding place, a clock step as a hiding place, and the
control check's own bars. Expected results are the contract AFTER the fixes this pass led to; a row that
comes back BUG is a regression.

What this pass goes after:
  - a new chain session needs no key: an unsigned session, or one signed with the forger's own key and announced
    in a planted START, used to hide a cut at the end or in the middle (the single-session rule KEY_CHANGED
    does not reach across sessions)
  - stripping every signature from the links while the START marker still announces the device key
  - a witness whose heads belong to a session the file no longer holds (the whole last session removed at a
    witnessed head; a session's links stripped)
  - a session whose recorder clock stepped back got no signed-time check at all, so the human stretch could be
    moved in bag time without TIME_MOVED
  - a mode source that flaps between AUTONOMOUS sub-modes keeps every control segment under the
    5-distinct-messages bar; command traffic planted on a topic the chain never covered counted as evidence
    against the maker; unchained control reports after the last chained one filled a reporting hole

Run from the repository root:  python tests/attacks/forgery5.py
Writes results-forgery5.json next to this file; logs go to out/.
"""
import json
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import attacklib as A
from attacklib import CHAIN_TOPIC, CONTROL_TOPIC, SESSION_TOPIC, ChainBuilder

T = A.Table()
NS = 1_000_000_000
A.OUT.mkdir(parents=True, exist_ok=True)


def slug(s):
    import re

    return re.sub(r"[^A-Za-z0-9_.-]+", "_", s)[:60].strip("_")


def fail_with(*codes):
    return lambda r: "OK" if r["exit"] == 1 and any(c in r["fails"] for c in codes) and not r["traceback"] else "BUG"


def clean(r):
    return "OK" if r["exit"] == 0 and not r["traceback"] else "BUG"


def session_msg(msgs, encoding, event, t, sid, prev_sid=None, note=None, pubkey=None):
    tpl = next(m for m in msgs if m.topic == SESSION_TOPIC)
    none = None if encoding == "json" else ""
    b = tpl.body()
    b.update(event=event, session_id=sid, prev_session_id=prev_sid if prev_sid is not None else none, note=note if note is not None else none, device_pubkey=pubkey if pubkey is not None else none, stamp={"sec": t // NS, "nanosec": t % NS})
    return tpl.with_body(b).clone(log_time=t, publish_time=t)


def control_msg(msgs, encoding, t, mode, op=None, reason=None):
    tpl = next(m for m in msgs if m.topic == CONTROL_TOPIC)
    none = None if encoding == "json" else ""
    b = tpl.body()
    names = {0: "NO_COMMAND", 1: "AUTONOMOUS", 2: "AUTONOMOUS_STEER_ONLY", 3: "AUTONOMOUS_VELOCITY_ONLY", 4: "MANUAL", 5: "DISENGAGED", 6: "NOT_READY"}
    b.update(mode=mode, mode_name=names[mode], operator_ref=op if op is not None else none, reason=reason if reason is not None else none, stamp={"sec": t // NS, "nanosec": t % NS})
    return tpl.with_body(b).clone(log_time=t, publish_time=t)


def chain_over(msgs, payload, session_id, signer, tpl_c):
    """Fresh chain (seq 1, prev = zeros) over payload in log_time order; returns payload interleaved with its links."""
    cb = ChainBuilder(session_id, signer)
    out = []
    for m in sorted(payload, key=lambda m: m.log_time):
        rec = cb.add(m.topic, m.data, m.log_time)
        out.append(m)
        out.append(tpl_c.with_body(rec).clone(log_time=m.log_time, publish_time=m.log_time))
    return out


def run_both(name, mutate, expected, verdict_fn, witness="base", pubkey="base", who_at=None, base="base"):
    for encoding in ("json", "cdr"):
        src = A.OUT / f"{base}-{encoding}"
        header, msgs = A.read_mcap(src)
        new = mutate(list(msgs), encoding)
        out = A.OUT / f"f5-{slug(name)}-{encoding}.mcap"
        A.write_mcap(out, header, new)
        w = str(src) + ".witness.json" if witness == "base" else witness
        k = str(src) + ".pubkey.pem" if pubkey == "base" else pubkey
        r = A.verify(out, witness=w, pubkey=k)
        note = ""
        if who_at:
            rw = A.quaill("who", str(out), "--at", who_at, "--witness", w)
            note = f"who --at {who_at}: " + " | ".join(ln.strip() for ln in rw["stdout"].strip().splitlines()[:2])[:200]
        T.add(f"{name} [{encoding}]", expected, r, verdict_fn(r), note)


def rel(msgs, m):
    return A.rel(msgs, m)


# ---------------------------------------------------------------- 1. a new session as a hiding place ----------------------------------------------------------------
def cut_end_unsigned_session(msgs, encoding):
    """Cut at 05:00 and append a CLEAN_SHUTDOWN chained as link 1 of an UNSIGNED new session. No key needed."""
    kept = [m for m in msgs if rel(msgs, m) <= 300]
    tpl_c = next(m for m in msgs if m.topic == CHAIN_TOPIC)
    t = kept[-1].log_time + NS // 5
    sd = session_msg(kept, encoding, "CLEAN_SHUTDOWN", t, "s-001")
    return kept + chain_over(kept, [sd], "rec-0002", None, tpl_c)


run_both("cut-end + CLEAN_SHUTDOWN chained in an UNSIGNED new session (no key, no witness)", cut_end_unsigned_session, "an unsigned session next to a signed one is a forgery: SIGNATURE_PARTIAL or KEY_MISMATCH fail, exit 1", fail_with("SIGNATURE_PARTIAL", "KEY_MISMATCH"), witness="", pubkey="")


def cut_middle_new_session(signer, announce):
    def mutate(msgs, encoding):
        """Erase 05:00-07:00 (the bumper contact at 05:30 with it); rebuild everything after as a new session,
        shifted 2 min earlier in bag time so no gap shows. signer=None: unsigned; else the forger's key."""
        a, b = 300.0, 420.0
        head = [m for m in msgs if rel(msgs, m) < a]
        shift = int((b - a) * NS) - NS // 5
        tail = [m.clone(log_time=m.log_time - shift, publish_time=m.publish_time - shift) for m in msgs if rel(msgs, m) >= b and m.topic != CHAIN_TOPIC]
        tpl_c = next(m for m in msgs if m.topic == CHAIN_TOPIC)
        if announce:
            tail.insert(0, session_msg(msgs, encoding, "START", tail[0].log_time - NS // 10, "rec-0002", note="quaill_recorder restarted", pubkey=signer.pub_hex()))
        return head + chain_over(msgs, tail, "rec-0002", signer, tpl_c)

    return mutate


run_both("cut-middle-2min + tail rebuilt as UNSIGNED new session, gap closed (no key, no witness)", cut_middle_new_session(None, False), "SIGNATURE_PARTIAL or KEY_MISMATCH fail, exit 1", fail_with("SIGNATURE_PARTIAL", "KEY_MISMATCH"), witness="", pubkey="")
run_both("cut-middle-2min + tail rebuilt as new session SIGNED with forger's key, own START announces it (no witness)", cut_middle_new_session(A.FRESH_SIGNER, True), "two keys across one bag's sessions: KEY_CHANGED fail, exit 1", fail_with("KEY_CHANGED", "KEY_MISMATCH"), witness="", pubkey="")


def strip_signatures(msgs, encoding):
    """Blank sig and key_id on every link; the START marker still announces the device key."""
    out = []
    for m in msgs:
        if m.topic == CHAIN_TOPIC:
            b = m.body()
            b["sig"] = ""
            b["key_id"] = ""
            m = m.with_body(b)
        out.append(m)
    return out


run_both("strip every signature, START still announces the device key (no witness, no --pubkey)", strip_signatures, "an announced key with no signatures: KEY_MISMATCH fail, exit 1", fail_with("KEY_MISMATCH"), witness="", pubkey="")


# ---------------------------------------------------------------- 2. the witness knows a session the file does not hold ----------------------------------------------------------------
for enc in ("json", "cdr"):
    info = A.gen(f"f5-restart-{enc}", defect="sidecar-restart", encoding=enc)
    header, msgs = A.read_mcap(info["path"])
    w = json.loads(pathlib.Path(info["witness"]).read_text())
    # a. remove the whole second recorder session, cutting the first at its last witnessed head
    heads1 = [e for e in w["entries"] if e["session_id"] == "rec-0001"]
    cut_at = max(e["recv_time"] for e in heads1)
    kept = [m for m in msgs if m.log_time <= cut_at]
    out = A.OUT / f"f5-remove-last-session-{enc}.mcap"
    A.write_mcap(out, header, kept)
    r = A.verify(out, witness=info["witness"], pubkey=info["pubkey"])
    T.add(f"remove the whole LAST recorder session at a witnessed head, witness named [{enc}]", "witness holds a later session: WITNESS_LATER_SESSION, L1 not PASS, ENDING_UNEXPLAINED fail, exit 1", r, "OK" if r["exit"] == 1 and "WITNESS_LATER_SESSION" in r["codes"] and r["grades"].get("L1 integrity") != "PASS" and "ENDING_UNEXPLAINED" in r["fails"] else "BUG")
    # b. strip the second session's links only; its heads are inside the file's span
    kept = [m for m in msgs if not (m.topic == CHAIN_TOPIC and (m.body() or {}).get("session_id") == "rec-0002")]
    out = A.OUT / f"f5-strip-second-session-links-{enc}.mcap"
    A.write_mcap(out, header, kept)
    r = A.verify(out, witness=info["witness"], pubkey=info["pubkey"])
    T.add(f"strip the second session's links; the witness has its heads inside the file's span [{enc}]", "WITNESS_SESSION_MISSING fail, L1 FAIL, exit 1", r, "OK" if r["exit"] == 1 and "WITNESS_SESSION_MISSING" in r["fails"] and r["grades"].get("L1 integrity") == "FAIL" else "BUG")
    # guard: the honest two-session log with the same witness
    r = A.verify(info["path"], witness=info["witness"], pubkey=info["pubkey"])
    T.add(f"GUARD sidecar-restart, both sessions present, witness named [{enc}]", "exit 0, L1 PASS", r, "OK" if r["exit"] == 0 and r["grades"].get("L1 integrity") == "PASS" else "BUG")


# ---------------------------------------------------------------- 3. a clock step as a hiding place ----------------------------------------------------------------
def move_human_in_bag_time(msgs, encoding):
    """The move-human defect by hand: the MANUAL stretch (01:00-01:30) swaps places in bag time with 05:30-06:00, where the bumper contact is. Bytes and links untouched."""
    shift = 270 * NS
    out = []
    for m in msgs:
        r = rel(msgs, m)
        if 60 <= r < 90:
            out.append(m.clone(log_time=m.log_time + shift, publish_time=m.publish_time + shift))
        elif 330 <= r < 360:
            out.append(m.clone(log_time=m.log_time - shift, publish_time=m.publish_time - shift))
        else:
            out.append(m)
    return out


for enc in ("json", "cdr"):
    info = A.gen(f"f5-clockback-{enc}", defect="clock-back", encoding=enc)
    header, msgs = A.read_mcap(info["path"])
    out = A.OUT / f"f5-clockback-move-human-{enc}.mcap"
    A.write_mcap(out, header, move_human_in_bag_time(msgs, enc))
    r = A.verify(out, witness=info["witness"], pubkey=info["pubkey"])
    rw = A.quaill("who", str(out), "--at", "5:30", "--witness", info["witness"])
    note = "who --at 5:30: " + " | ".join(ln.strip() for ln in rw["stdout"].strip().splitlines()[:1])[:160]
    T.add(f"clock-back log + human stretch moved onto the bumper contact in bag time [{enc}]", "a clock step must not switch the signed-time check off: TIME_MOVED fail, exit 1", r, fail_with("TIME_MOVED")(r), note)
    r = A.verify(info["path"], witness=info["witness"], pubkey=info["pubkey"])
    T.add(f"GUARD clock-back log untouched [{enc}]", "exit 0, TIME_JUMP warn, no TIME_MOVED", r, "OK" if r["exit"] == 0 and "TIME_JUMP" in r["codes"] and "TIME_MOVED" not in r["codes"] else "BUG")


def shift_tail_after_gap(info_path):
    def mutate(msgs, encoding):
        """Gap log (no messages 03:20-05:20): everything after the gap moves 1 min 58 s earlier in bag time, so the gap all but closes."""
        shift = 118 * NS
        return [m.clone(log_time=m.log_time - shift, publish_time=m.publish_time - shift) if rel(msgs, m) >= 320 else m for m in msgs]

    return mutate


for enc in ("json", "cdr"):
    info = A.gen(f"f5-gap-{enc}", defect="gap", encoding=enc)
    header, msgs = A.read_mcap(info["path"])
    out = A.OUT / f"f5-gap-tail-shifted-{enc}.mcap"
    A.write_mcap(out, header, shift_tail_after_gap(info["path"])(msgs, enc))
    r = A.verify(out, witness=info["witness"], pubkey=info["pubkey"])
    T.add(f"GUARD gap log, tail shifted 118 s earlier to close the gap (no clock step) [{enc}]", "one offset per session still: TIME_MOVED fail, exit 1", r, fail_with("TIME_MOVED")(r))


# ---------------------------------------------------------------- 4. the control check's own bars ----------------------------------------------------------------
def mode_flapping(msgs, encoding):
    """Maker (device key): during the hidden human stretch 06:00-06:20 the mode source reports AUTONOMOUS / STEER_ONLY / VELOCITY_ONLY in turn every 0.4 s, so no segment holds 5 distinct teleop messages. Everything rechained with the real key."""
    out = [m for m in msgs if not (m.topic == CONTROL_TOPIC and 360 <= rel(msgs, m) < 380)]
    t0 = msgs[0].log_time
    k = 0
    t = t0 + 360 * NS
    while t < t0 + 380 * NS:
        out.append(control_msg(msgs, encoding, t, 1 + k % 3))
        k += 1
        t += 2 * NS // 5
    return A.rechain(out, signer=A.DEMO_SIGNER)


for enc in ("json", "cdr"):
    A.gen(f"f5-hidden-base-{enc}", defect="hidden-teleop", encoding=enc)
run_both("hidden teleop + mode flapping every 0.4 s between AUTONOMOUS sub-modes (maker rechain)", mode_flapping, "the stretch between human segments counts as one: CONTROL_INCONSISTENT fail, exit 1", fail_with("CONTROL_INCONSISTENT"), witness="", base="f5-hidden-base")


def plant_new_operator_topic(msgs, encoding):
    """Claimant: eight distinct messages on /remote/cmd_vel, a topic the chain never covered, at 05:00 while control was AUTONOMOUS."""
    tpl = next(m for m in msgs if m.topic == "/teleop/cmd_vel")
    for k in range(8):
        b = tpl.body()
        b["linear"] = {"x": 0.1 * (k + 1), "y": 0.0, "z": 0.0}
        b["angular"] = {"x": 0.0, "y": 0.0, "z": 0.05 * k}
        t = msgs[0].log_time + 300 * NS + k * NS // 4
        msgs.append(tpl.with_body(b).clone(topic="/remote/cmd_vel", log_time=t, publish_time=t))
    return msgs


run_both(
    "plant 8 distinct commands on a NEVER-chained operator topic while AUTONOMOUS (claimant)",
    plant_new_operator_topic,
    "with a chain in the log, only chained messages are evidence: no CONTROL_INCONSISTENT, OPERATOR_TOPIC_UNCHAINED warn, L2 control PASS, exit 0",
    lambda r: "OK" if r["exit"] == 0 and "CONTROL_INCONSISTENT" not in r["codes"] and "OPERATOR_TOPIC_UNCHAINED" in r["codes"] and r["grades"].get("L2 control") == "PASS" else "BUG",
)


for enc in ("json", "cdr"):
    info = A.gen(f"f5-hole-{enc}", defect="handover-back-missing", encoding=enc)
    header, msgs = A.read_mcap(info["path"])
    t0 = msgs[0].log_time
    for s in range(61, 601):
        if s < 90:
            msgs.append(control_msg(msgs, enc, t0 + s * NS, 4, "op-7f3a"))
        else:
            msgs.append(control_msg(msgs, enc, t0 + s * NS, 1, None, "operator released control" if s == 90 else None))
    out = A.OUT / f"f5-fill-report-hole-{enc}.mcap"
    A.write_mcap(out, header, msgs)
    r = A.verify(out, witness=info["witness"], pubkey=info["pubkey"])
    T.add(f"control reports stop after the takeover; the hole is filled with UNCHAINED reports [{enc}]", "the chain ran on until 10:00, so reports without links inside that stretch are inserted: MESSAGE_UNCHAINED fail, exit 1", r, fail_with("MESSAGE_UNCHAINED")(r))

# guards for the bars above
for enc in ("json", "cdr"):
    info = A.gen(f"f5-hidden-{enc}", defect="hidden-teleop", encoding=enc)
    r = A.verify(info["path"], witness=info["witness"], pubkey=info["pubkey"])
    T.add(f"GUARD hidden-teleop (chained teleop topic) still caught [{enc}]", "CONTROL_INCONSISTENT fail", r, fail_with("CONTROL_INCONSISTENT")(r))
    info = A.gen(f"f5-unsigned-{enc}", encoding=enc, sign=False)
    r = A.verify(info["path"], witness=info["witness"], pubkey="")
    T.add(f"GUARD recorder without a key: unsigned chain, no key announced [{enc}]", "exit 0, UNSIGNED info, no KEY_MISMATCH", r, "OK" if r["exit"] == 0 and "UNSIGNED" in r["codes"] and "KEY_MISMATCH" not in r["codes"] else "BUG")
    for defect in ("crash", "clean-restart", "sidecar-restart"):
        info = A.gen(f"f5-{defect}-{enc}", defect=defect, encoding=enc)
        r = A.verify(info["path"], witness=info["witness"], pubkey=info["pubkey"])
        T.add(f"GUARD {defect}, witness and key named [{enc}]", "exit 0", r, clean(r))

T.dump("forgery5")
