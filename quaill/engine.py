"""Runs every check on one log and holds the result. Formatting lives in report.py."""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

from . import __version__
from .chain import ChainResult, load_witness, verify_chain
from .checks.completeness import CompletenessResult, check_completeness
from .checks.control import ControlResult, check_control
from .checks.described import check_beside, check_described
from .checks.format import check_format
from .checks.motion import MotionResult, check_motion
from .checks.owncmd import read_as_commands
from .checks.sources import SourcesResult, check_sources
from .checks.trace import command_vector, may_be_command
from .checks.profile import ProfileResult, apply_mapping, check_profile, load_mapping, load_profile
from .findings import NS, Finding, fmt_rel
from .mcapio import CHAIN_TOPIC, LogFile, UnreadableLog, read_log


BESIDE = ("CLAIMS_UNREADABLE", "TSA_CERT_UNREADABLE", "WITNESS_UNREADABLE")  # a file given along with the log that can't be used: the check fails, but the log's format is not to blame


@dataclass
class Report:
    path: str
    setup: object | None = None  # setup.Setup, if a setup file was used
    alone: object | None = None  # the same check of who was driving, without the setup file's word on motors, person and software
    tool_version: str = __version__
    log: LogFile | None = None
    error: str | None = None
    profile: dict | None = None
    witness_path: str | None = None
    pubkey_path: str | None = None
    tsa_cert_path: str | None = None
    witness_from_log: bool = False  # found next to the log rather than named with --witness
    pubkey_from_log: bool = False  # found next to the log rather than named with --pubkey
    format_findings: list[Finding] = field(default_factory=list)
    chain: ChainResult | None = None
    control: ControlResult | None = None
    completeness: CompletenessResult | None = None
    motion: MotionResult | None = None
    sources: SourcesResult | None = None
    profile_result: ProfileResult | None = None

    @property
    def findings(self) -> list[Finding]:
        out = list(self.format_findings)
        for part in (self.chain, self.control, self.sources, self.motion, self.completeness, self.profile_result):
            if part is not None:
                out.extend(part.findings)
        return out

    def has(self, code: str) -> bool:
        return any(f.code == code for f in self.findings)

    def count(self, severity: str) -> int:
        return sum(1 for f in self.findings if f.severity == severity)

    def grades(self) -> dict[str, str]:
        g = {}
        if self.error:
            return {"L0 format": "UNREADABLE"}
        g["L0 format"] = "FAIL" if any(f.severity == "fail" and f.code not in BESIDE for f in self.format_findings) else "PASS"
        c = self.chain
        if c is None or not c.present:
            g["L1 integrity"] = "NOT ASSESSABLE"
        elif any(f.severity == "fail" for f in c.findings):
            g["L1 integrity"] = "FAIL"
        elif not c.witness_confirms or c.open_points:  # no witness, one that came with the log, or one that does not reach the last session; or something no file can settle
            g["L1 integrity"] = "PARTIAL"
        else:
            g["L1 integrity"] = "PASS"
        ct = self.control
        if ct is None or not ct.present:
            g["L2 control"] = "NOT ASSESSABLE"
        else:
            g["L2 control"] = "FAIL" if any(f.severity == "fail" for f in ct.findings) else "PARTIAL" if ct.from_claims or ct.doubts or not (c and c.present) else "PASS"
        cp = self.completeness
        g["L2 completeness"] = "FAIL" if cp and any(f.severity == "fail" for f in cp.findings) else "PARTIAL" if cp and (cp.unsealed or any(not x.explained for x in cp.gaps)) else "PASS"
        pr = self.profile_result
        if pr is None:
            g["profile"] = "NOT RUN"
        else:
            g["profile"] = "FAIL" if any(f.severity == "fail" for f in pr.findings) else "PASS"
        return g

    @property
    def exit_code(self) -> int:
        if self.error:
            return 2
        return 1 if self.count("fail") else 0


def unread(log: LogFile, topic: str, stick: bool) -> str:
    """the type of this topic's messages if none of them is a drive command (or, with stick, a joystick), else nothing"""
    kinds = {(m.schema_name or "of no named type").rsplit("/", 1)[-1] for m in log.messages if m.topic == topic}
    if stick and any(k.lower() == "joy" for k in kinds):
        return ""
    for m in log.messages:
        if m.topic == topic and m.data is not None and may_be_command(m.encoding, m.schema_name, m.data) and len(command_vector(m.body()) or ()) == 6:
            return ""
    return ", ".join(sorted(kinds))


def left_out(ct, alone, start: int) -> str:
    """what the log shows by itself and the setup file's word took away. Such a word may be right, but never silent"""
    from .plain import merged, without

    if ct.present:
        kept = {(f.code, f.t_start) for f in ct.findings if f.severity == "fail"}
        gone = [f.message for f in alone.findings if f.severity == "fail" and (f.code, f.t_start) not in kept]
        return f"without the setup file this check fails: {gone[0]}" if gone else ""
    found = lambda r: merged([(x[0], x[1]) for x in r.driven] + [(d.t_start, d.t_end) for d in r.doubts] + [(x[0], x[1]) for x in r.stick_loose])
    gone = [x for x in without(found(alone), found(ct)) if x[1] - x[0] > NS]
    if not gone:
        return ""
    sure = any(a < y and x < b for a, b in gone for x, y, *_ in alone.driven)
    sticks = sorted({x[4] for x in alone.driven if x[4]} | {d.stick for d in alone.doubts if d.stick})
    when = ", ".join(f"{fmt_rel(a, start)} to {fmt_rel(b, start)}" for a, b in gone[:6]) + (f" and {len(gone) - 6} more" if len(gone) > 6 else "")
    return f"from {when} the log by itself {'shows a person probably driving' if sure else 'looks as if a person may have driven'}{f', by the joystick messages on ' + ', '.join(sticks) if sticks else ''}. Only the setup file's word speaks against it"


def default_witness_path(log_path: str) -> str | None:
    p = Path(log_path)
    cands = [p.with_name(p.name + ".witness.json"), p.with_suffix(".witness.json")]
    if p.is_dir():
        cands += [p / "witness.json", p / "witness"]  # a recorder's witness file(s) copied into the bag directory
    for cand in cands:
        if cand.is_file() or (cand.is_dir() and any(cand.glob("*.json"))):
            return str(cand)
    return None


def default_pubkey_path(log_path: str) -> str | None:
    p = Path(log_path)
    for cand in (p.with_name(p.name + ".pubkey.pem"), p.with_suffix(".pubkey.pem"), p / "device.pubkey.pem" if p.is_dir() else None):
        if cand is not None and cand.is_file():
            return str(cand)
    return None


def run(path: str, profile_name: str | None = "quaill-control", witness_path: str | None = None, gap_seconds: float = 2.0, pubkey_path: str | None = None, tsa_cert_path: str | None = None, mapping_path: str | None = None, claims_path: str | None = None, commands: tuple | list = (), setup=None) -> Report:
    """setup: what somebody who knows the robot says about its topics (setup.Setup). It is a word, not evidence, and the report says that it was used."""
    rep = Report(path=path, setup=setup)
    auto = profile_name == "auto"  # the recorder's own rules, unless the log never had anything to do with that recorder
    if auto:
        profile_name = "quaill-control"
    tsa_cert = None
    if tsa_cert_path:
        try:
            from .receipts import load_tsa_cert

            tsa_cert = load_tsa_cert(tsa_cert_path)
            rep.tsa_cert_path = tsa_cert_path
        except Exception as e:
            rep.format_findings.append(Finding("TSA_CERT_UNREADABLE", "L1", "fail", f"TSA certificate {tsa_cert_path} could not be read: {e}; receipts were not checked against it"))
    if profile_name and profile_name.lower() != "none":
        rep.profile = load_profile(profile_name)
        if mapping_path:  # the fleet's own topic and field names for this profile (profiles/MAPPING.md)
            rep.profile = apply_mapping(rep.profile, load_mapping(mapping_path))
    elif mapping_path:
        raise ValueError("--map needs a profile to map (--profile is 'none')")
    # keep message bytes only where a check will look inside them
    keep = {x for t in [*commands, *(setup.own_commands if setup else ())] for x in (t, "/" + t)}
    if rep.profile:
        keep |= {i["topic"] for i in rep.profile.get("items", []) if "topic" in i}
        if rep.profile.get("events", {}).get("topic"):
            keep.add(rep.profile["events"]["topic"])
    try:
        rep.log = read_log(path, keep)
        if setup:
            if gone := setup.absent(rep.log.topic_counts):
                rep.format_findings.append(Finding("SETUP_NOT_IN_LOG", "L0", "warn", f"the setup file names {', '.join(gone[:6])}{f' and {len(gone) - 6} more' if len(gone) > 6 else ''}, and this log has no such topic: a typo, a robot that was changed since, or a recording that left it out"))
        if commands:
            read_as_commands(rep.log, commands)
        for t, what, stick in ([(t, "reaches the motors", False) for t in setup.motors] + [(t, "is steered with only by a person", True) for t in setup.person]) if setup else ():
            if t in rep.log.topic_counts and t not in setup.own_commands and (kind := unread(rep.log, t, stick)):
                rep.format_findings.append(Finding("SETUP_NOT_USED", "L0", "warn", f"the setup file says that {t} {what}, but its messages ({kind}) aren't drive commands of a kind that this tool reads, so that answer changed nothing. If they do steer the robot, name the topic under own_commands as well"))
        for t in setup.own_commands if setup else ():  # it is used for every log of this robot: one topic that can't be read this time must not cost the whole answer
            if t in rep.log.topic_counts and t not in rep.log.own_commands:
                before = rep.log.own_commands
                try:
                    read_as_commands(rep.log, [t])
                    rep.log.own_commands = (*before, t)
                except UnreadableLog as e:
                    rep.format_findings.append(Finding("SETUP_NOT_USED", "L0", "warn", f"the setup file says that {t} steers the robot, and it couldn't be read as commands: {e}"))
    except UnreadableLog as e:
        rep.error = str(e)
        return rep
    except Exception as e:  # anything else the reader throws is still "unreadable"
        rep.error = f"{type(e).__name__}: {e}"
        return rep
    log = rep.log
    if auto and not mapping_path and not any(t.startswith("/quaill/") for t in log.topic_counts) and not (witness_path or default_witness_path(path) or pubkey_path or default_pubkey_path(path)):
        rep.profile = None
        rep.format_findings.append(Finding("ORDINARY_LOG", "L0", "info", "this log has no Quaill Records channels, so only the built-in checks ran. Use 'quaill drove' to see who was driving. If this robot does run Quaill Records' recorder, they were removed: check again with --profile quaill-control"))

    asked_for_witness = bool(witness_path)
    witness_from_log = False
    if witness_path is None:
        witness_path = default_witness_path(path)
        witness_from_log = witness_path is not None
    witness = None
    if witness_path:
        try:
            witness = load_witness(witness_path)
            rep.witness_path = witness_path
        except Exception as e:  # a witness the caller named but the checker could not use must not end in "meets checks"
            rep.format_findings.append(Finding("WITNESS_UNREADABLE", "L1", "fail" if asked_for_witness else "warn", f"witness file {witness_path} could not be read: {e}" + ("; the end of the log was not checked against it" if asked_for_witness else "")))

    rep.witness_from_log = witness_from_log and witness is not None
    if pubkey_path is None:
        pubkey_path = default_pubkey_path(path)
        rep.pubkey_from_log = pubkey_path is not None
    rep.pubkey_path = pubkey_path or None

    described = check_described(log, CHAIN_TOPIC in log.topic_counts)  # first: it puts right how the messages are read
    rep.format_findings.extend(check_format(log))
    op_topics = (rep.profile or {}).get("operator_command_topics")
    rep.chain = verify_chain(log, witness, rep.pubkey_path, tsa_cert, op_topics, rep.witness_from_log, rep.pubkey_from_log)
    if rep.chain.present:
        rep.chain.findings[:0] = described
        rep.chain.findings.extend(check_beside(log))
    else:
        rep.format_findings.extend(described)
    claims = None
    if claims_path:
        from .claims import ClaimsUnreadable, load_claims

        try:
            claims = load_claims(claims_path, log.start or 0, log.end or 0)
        except ClaimsUnreadable as e:  # named by the caller, so it must not end in "meets checks"
            rep.format_findings.append(Finding("CLAIMS_UNREADABLE", "L2", "fail", f"the account in {claims_path} could not be used: {e}; nothing was held against it"))
    told = [set(x) or None for x in (setup.motors, setup.person, setup.software)] if setup else []
    rep.control = check_control(log, op_topics, rep.chain.signed_time, rep.chain, claims, *told)
    if any(told):
        rep.alone = check_control(log, op_topics, rep.chain.signed_time, rep.chain, claims)
        if text := left_out(rep.control, rep.alone, log.start or 0):
            rep.format_findings.append(Finding("SETUP_LEFT_OUT", "L2", "fail" if rep.control.present else "warn", text))
    signed = rep.chain.signed_time
    rep.sources = check_sources(log, lambda m: signed.get(id(m), m.log_time), rep.chain.unlinked_ids)
    rep.motion = check_motion(log, rep.chain)
    rep.completeness = check_completeness(log, rep.chain, int(gap_seconds * NS))
    if rep.profile is not None:
        rep.profile_result = check_profile(log, rep.profile)
    return rep
