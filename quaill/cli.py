"""Command line. Exit codes: 0 meets checks, 1 does not, 2 unreadable or usage error, 3 (who, --said) no answer in the log."""
from __future__ import annotations

import argparse
import json
import os
import re
import shlex
import subprocess
import sys
from datetime import datetime, timezone
from glob import glob
from pathlib import Path

from . import __version__, table
from .checks.profile import list_profiles
from .engine import Report, run
from .findings import clean, fmt_abs
from .gen import CONTAINERS, SCENARIOS, generate
from .flight import check_flight, is_flight_log, render_flight
from .hdf5 import _natural
from .inputs import _sha_file
from .limits import elsewhere
from .lerobot import check_dataset, is_dataset, render_dataset
from .mcapio import UnreadableLog, read_log
from .report import parse_time, drove_json, drove_total, render_drove, render_drove_total, render_json, render_text, render_who


def case(scenario, defect, note, exit_code, code=None, *, witness=True, pubkey=True, profile="quaill-control", encodings=("json", "cdr"), container="mcap", point_at=None):
    return dict(scenario=scenario, defect=defect, note=note, exit=exit_code, code=code, witness=witness, pubkey=pubkey, profile=profile, encodings=encodings, container=container, point_at=point_at)


DEMO_CASES = [
    # planted defects, single mcap, both encodings
    case("delivery", None, "clean log", 0),
    case("delivery", "clock-back", "recorder clock set back 40 s mid-run; chain intact", 0, "TIME_JUMP"),
    case("delivery", "sidecar-restart", "chain sidecar killed and restarted mid-bag; two chains, 10 s unchained", 0, "CHAIN_RESTART"),
    case("delivery", "late-start", "bag started 45 s after the recorder (the usual ros2 bag record case)", 0, "CHAIN_STARTS_LATE"),
    case("delivery", "edit", "human stretch rewritten as AUTONOMOUS", 1, "MESSAGE_EDITED"),
    case("delivery", "delete", "human stretch deleted", 1, "CHAIN_BROKEN"),
    case("delivery", "delete-rechain", "deleted and chain rebuilt; only the witness can tell", 1, "WITNESS_MISMATCH"),
    case("delivery", "truncate", "end cut off, forged shutdown appended; only the witness can tell", 1, "TRUNCATED"),
    case("delivery", "truncate", "same file, no witness: NOT detectable, by design", 0, "UNWITNESSED", witness=False),
    case("delivery", "gap", "2 min silence, no markers", 1, "GAP_UNEXPLAINED"),
    case("delivery", "crash", "2 min silence, crash note on restart", 0, "GAP_EXPLAINED"),
    case("delivery", "clean-restart", "clean shutdown, restart", 0, "GAP_EXPLAINED"),
    case("delivery", "cutoff", "recorder died; witness confirms nothing was cut", 0, "ENDING_UNMARKED"),
    case("delivery", "cutoff", "recorder died; no witness, so cut or crash is unknown", 1, "ENDING_UNEXPLAINED", witness=False),
    case("delivery", "no-operator", "human in control, nobody named", 1, "OPERATOR_MISSING"),
    case("delivery", "handover-back-missing", "control reports stop after takeover", 1, "CONTROL_UNKNOWN"),
    case("delivery", "hidden-teleop", "human drove via teleop while reports said AUTONOMOUS (mode source lied)", 1, "CONTROL_INCONSISTENT"),
    case("delivery", "move-human", "human stretch moved to the bumper contact in bag time only; signed times put it back", 1, "TIME_MOVED"),
    # signatures: what a device key buys without a witness
    case("delivery", None, "clean, no witness, device key supplied: signed and trusted, end unverified", 0, "SIGNED_TRUSTED", witness=False),
    case("delivery", "rechain-nokey", "thorough outsider forgery, own key; device key supplied, no witness", 1, "KEY_MISMATCH", witness=False),
    case("delivery", "rechain-nokey", "same forgery, no device key, no witness: self-consistent, NOT detectable", 0, "SIGNED_ANNOUNCED", witness=False, pubkey=False),
    case("delivery", "truncate-nokey", "outsider cut the end, forged shutdown with own key; no witness needed", 1, "KEY_CHANGED", witness=False),
    case("remote-vehicle", None, "clean StVFernLV log", 0, profile="stvfernlv-anlage3", encodings=("json",)),
    case("remote-vehicle", "unpaired", "remote driving never ended", 1, "PROFILE_EVENT_UNPAIRED", profile="stvfernlv-anlage3", encodings=("json",)),
    case("remote-vehicle", "window", "no telemetry in the 10 s before a fault", 1, "PROFILE_WINDOW_INCOMPLETE", profile="stvfernlv-anlage3", encodings=("json",)),
    case("alks-vehicle", None, "clean UN R157 DSSAD occurrence list", 0, profile="un-r157-dssad", encodings=("json",)),
    case("alks-vehicle", "unpaired", "second ACTIVATION never closed by a DEACTIVATION entry", 1, "PROFILE_EVENT_UNPAIRED", profile="un-r157-dssad", encodings=("json",)),
    case("alks-vehicle", "no-version", "DSSAD entries carry no software version (8.3.2)", 1, "PROFILE_FIELD_MISSING", profile="un-r157-dssad", encodings=("json",)),
    # the same log in the containers real robots produce (cdr only)
    case("delivery", None, "rosbag2 directory, mcap storage", 0, encodings=("cdr",), container="rosbag2-mcap"),
    case("delivery", None, "rosbag2 directory split in 2 mcap files; chain spans both", 0, encodings=("cdr",), container="rosbag2-mcap-split"),
    case("delivery", "edit", "split bag, human stretch rewritten", 1, "MESSAGE_EDITED", encodings=("cdr",), container="rosbag2-mcap-split"),
    case("delivery", None, "rosbag2 directory, mcap storage, file-level zstd", 0, encodings=("cdr",), container="rosbag2-mcap-filezstd"),
    case("delivery", None, "rosbag2 directory, sqlite3 storage (Humble default)", 0, encodings=("cdr",), container="rosbag2-sqlite"),
    case("delivery", "truncate", "sqlite3 bag, end cut off", 1, "TRUNCATED", encodings=("cdr",), container="rosbag2-sqlite"),
    case("delivery", None, "sqlite3 storage with per-message zstd", 0, encodings=("cdr",), container="rosbag2-sqlite-zstd"),
    case("delivery", None, "single .db3 file without metadata.yaml", 0, encodings=("cdr",), container="rosbag2-sqlite", point_at="db3"),
    case("ros1-plain", None, "plain ROS 1 bag: nothing to grade above L0, says so", 0, "CHAIN_ABSENT", witness=False, profile="none", encodings=("ros1",)),
]


def _named(*paths) -> None:
    """a file the caller names has to be there: a typo is a usage error, not a fault of the log"""
    for p in paths:
        if p and not Path(p).exists() and not (len(p) in (64, 66, 130) and all(c in "0123456789abcdefABCDEF" for c in p)):  # a public key can be given as hex
            raise FileNotFoundError(f"no such file: {p}")


def _closing_of(rep: Report, command: list[str]) -> str:
    return _closing(rep.path, rep.log.sha256 if rep.log else None, rep.log.start if rep.log else None, command)


def _told(a):
    """the setup file, read before any log is: a typo in it must stop the run"""
    from .setup import load_setup

    return load_setup(a.setup) if a.setup else None


def cmd_setup(a) -> int:
    """the questions about one robot, with the topics of one of its logs. Answered once, the file goes with every later log of that robot"""
    from .setup import starter

    _named(a.log)
    if is_dataset(a.log) or is_flight_log(a.log):
        print("error: a setup file is about the topics of a ROS log, and this is " + ("a dataset" if is_dataset(a.log) else "a flight log"), file=sys.stderr)
        return 2
    text = json.dumps(starter(read_log(a.log)), indent=2, ensure_ascii=False) + "\n"
    if not a.out:
        print(text, end="")
        return 0
    try:
        with open(a.out, "x", encoding="utf-8", newline="\n") as f:  # x: answers that somebody filled in are never overwritten
            f.write(text)
    except FileExistsError:
        print(f"error: {a.out} is already there, and it may hold answers. Give another name", file=sys.stderr)
        return 2
    print(clean(f"Wrote {a.out}. Fill in the lists, then: quaill {_typed(['drove', a.log, '--setup', a.out])}"))
    return 0


def _typed(words: list[str]) -> str:
    """a command line as this computer's shell wants it, with quotes around names that have spaces"""
    return subprocess.list2cmdline(words) if os.name == "nt" else shlex.join(words)


def _seconds(text: str) -> float:
    try:
        n = float(text)
    except ValueError:
        n = 0.0
    if not 0 < n < 1e9:  # 0 or less would call every pause between two messages a gap
        raise argparse.ArgumentTypeError(f"{text!r} should be a number of seconds, more than 0")
    return n


def cmd_verify(a) -> int:
    given = (a.log, a.witness, a.pubkey, a.tsa_cert, a.map, a.claims, a.setup)
    _named(*given)
    if a.out and Path(a.out).exists() and any(x and Path(x).exists() and Path(x).samefile(a.out) for x in given):
        print(clean(f"error: --out {a.out} is one of the files to read, and the report would overwrite it. Give another name"), file=sys.stderr)
        return 2
    rep = run(a.log, a.profile, a.witness, a.gap_seconds, a.pubkey, a.tsa_cert, a.map, a.claims, setup=_told(a))
    if a.json:
        print(json.dumps(render_json(rep), indent=2))
    else:
        print(render_text(rep) + "\n\n" + _closing_of(rep, a.argv))
    if a.out:
        try:
            Path(a.out).write_text(json.dumps(render_json(rep), indent=2), encoding="utf-8")
        except OSError as e:
            print(f"error: cannot write the report to {a.out}: {e}", file=sys.stderr)
            return 2
    return rep.exit_code


def cmd_who(a) -> int:
    _named(a.log, a.witness)
    rep = run(a.log, "none", a.witness, a.gap_seconds)
    print(render_who(rep, a.at) + "\n\n" + _closing_of(rep, a.argv))
    if rep.error:
        return 2
    t = parse_time(a.at, rep.log.start)
    seen = rep.control.who_at(t) if rep.control and rep.control.present and rep.log.start <= t <= rep.log.end else None
    return 3 if seen is None or seen.mode is None else rep.exit_code


LOGS = (".mcap", ".db3", ".bag", ".ulg", ".bin", ".zst", ".zstd")
BESIDE = ("-wal", "-shm", "-journal", ".witness.json", ".pubkey.pem")  # files that go with a log


def _in_folder(folder: Path) -> tuple[list[str], list[str]]:
    """(the logs, the other files) of a folder and the folders in it. A ROS 2 bag or a dataset is a folder of its own, and one log."""
    found, other = [], []
    for at, folders, files in os.walk(folder):
        here = Path(at)
        folders.sort(key=_natural)
        if (here / "meta" / "info.json").is_file() or "metadata.yaml" in files and any(f.lower().endswith(LOGS) for f in files):
            found.append(at)
            folders.clear()
            continue
        for f in sorted(files, key=_natural):
            if elsewhere(here / f):  # a link to another computer: even a look at it would send the user's login there
                other.append(str(here / f))
            elif not f.lower().endswith(BESIDE):
                (found if f.lower().endswith(LOGS) or is_flight_log(here / f) else other).append(str(here / f))
    return found, other


def _logs(given: list[str]) -> tuple[list[str], list[str], list[str]]:
    """what the names on the command line stand for. Windows leaves *.ulg to the program; elsewhere the shell has filled it in"""
    names, found, other, unread = [], [], [], []
    for x in given:
        if any(c in x for c in "*?[") and not Path(x).exists():
            hits = sorted((h for h in glob(x, recursive=True) if not h.lower().endswith(BESIDE)), key=_natural)
            if not hits:
                raise FileNotFoundError(f"nothing goes by the name {x}")
            names += hits
        else:
            _named(x)
            names.append(x)
    for x in names:
        p = Path(x)
        set_of_files = is_dataset(x) and not (p / "meta" / "info.json").is_file()  # HDF5, RLDS, Zarr: such a file anywhere below makes the folder a dataset
        inside = _in_folder(p) if p.is_dir() and not (p / "metadata.yaml").is_file() and (set_of_files or not is_dataset(x)) else ([], [])
        if set_of_files:
            unread += [f for f in inside[0] if not f.lower().endswith(".bin") or is_flight_log(f)]
            inside = ([], [])
        found += inside[0] or [x]
        other += inside[1] if inside[0] else []
    return found, other, unread


def _trouble(e: BaseException) -> str:
    if isinstance(e, (OSError, ValueError, UnreadableLog)):
        return str(e)
    if isinstance(e, MemoryError):
        return "it needs more memory than there is"
    return f"it holds something that this checker doesn't expect ({type(e).__name__}). If it is a real log, that is the checker's fault: please report it"


def _closing(path: str, sha: str | None, start: int | None, command: list[str]) -> str:
    """The last line of a printed report, so that it can stand alone. The day of the check is only here: everything above it is the same whenever
    the same file is checked."""
    p = Path(path)
    if not sha and p.is_file():
        sha = _sha_file(p)[0]
    when = "" if start is None else f", recorded {fmt_abs(start)[:16].replace('T', ' ')} UTC by its own clock" if start > 10**18 else ", it doesn't say when it was recorded"  # a clock that was never set begins in 1970
    seal = f", SHA-256 {sha}{' over the files in it' if p.is_dir() else ''}" if sha else ""
    return clean(f"File {p.name or path}{seal}{when}. Checked {datetime.now(timezone.utc):%Y-%m-%d %H:%M} UTC with quaill-records {__version__}: quaill {_typed(command)}")


def _short(text: str) -> str:
    """the headline of a report"""
    lines = [x for x in text.split("\n")[1:] if x] or [text]
    head = next((x for x in lines if re.match(r"[A-Z][A-Z' ]{3}", x)), lines[0])
    head = re.split(r"\. |:$|: ", head)[0].rstrip(".")
    return head if len(head) <= 150 else head[:150] + "..."


def _doubtful(d) -> bool:
    """what --strict objects to"""
    return not isinstance(d, dict) and (d.exit_code or d.log and d.log.steps or any(f.code in ("DROVE_ON", "READINGS_COPIED", "PIECE_MAY_BE_GONE") for f in d.format_findings)) or isinstance(d, dict) and (d.get("damaged_files") or d.get("not_whole") or (d.get("missing_time") or {}).get("answer") == "missing" or d.get("contradictions", 0) > (d.get("autopilot") or "").startswith("PX4"))


def _drove_one(path: str, a) -> dict:
    """everything that is said about one log. It is let go again before the next one: a folder of them wouldn't fit into memory"""
    from .said import EXIT, dataset_fits, flight_fits, log_fits, words

    kind, sha, start, verdict = "log", None, 0, None
    try:
        kind = "dataset" if is_dataset(path) else "flight" if is_flight_log(path) else "log"
        check, show, fits = {"dataset": (check_dataset, render_dataset, dataset_fits), "flight": (check_flight, render_flight, flight_fits), "log": (lambda x: run(x, "none", "", commands=a.commands, setup=a.told), render_drove, log_fits)}[kind]
        d = check(path)
        text, verdict = show(d), fits(d, a.said) if a.said else None
        data = d if isinstance(d, dict) else drove_json(d)
        doubtful = bool(a.strict and _doubtful(d))
        sha, start = data.get("sha256"), (data.get("plain") or {}).get("start", 0) if kind == "flight" else data.get("start_ns", 0)
        text = text.removesuffix(f"\n\nSHA-256 {sha}")  # it is in the closing line
    except Exception as e:
        if os.environ.get("QUAILL_TRACEBACK"):
            raise
        d, doubtful = Report(path, error=_trouble(e)), False
        data, text = {"dataset" if kind == "dataset" else "log": path, "error": d.error}, clean(f"UNREADABLE: {d.error}")
        verdict = log_fits(d, a.said) if a.said else None
    wrong = bool(data.get("error"))
    start = None if wrong else start
    if verdict:
        data = {**data, "said": {"claim": a.said, "answer": verdict[0].lower(), "why": verdict[1]}}
    command = ["drove", path, *(x for c in a.commands for x in ("--commands", c)), *(["--setup", a.setup] if a.setup else []), *(["--said", a.said] if a.said else []), *(["--strict"] if a.strict else [])]
    return {
        "path": path, "kind": kind, "data": data, "wrong": wrong, "doubtful": doubtful, "code": EXIT[verdict[0]] if verdict else 0,
        "short": clean(text) if wrong else _short(text), "text": (words(a.said, verdict) + "\n" if verdict else "") + text,
        "closing": "" if a.json else _closing(path, sha, start, command), "light": None if isinstance(d, dict) else Report(path, error=d.error, control=d.control),
    }


def cmd_drove(a) -> int:
    _named(a.setup)
    a.told = _told(a)
    paths, other, unread = _logs(a.log)
    if (a.commands or a.setup) and all(is_dataset(x) or is_flight_log(x) for x in paths):
        print(f"error: {'--commands names a topic' if a.commands else '--setup is about the topics'} of a ROS log, and this is " + ("a dataset" if is_dataset(paths[0]) else "a flight log"), file=sys.stderr)
        return 2
    if a.csv and (no := table.writable(a.csv)):
        print(f"error: {clean(no)}", file=sys.stderr)
        return 2
    found, rows = [], []
    for x in paths:
        r = _drove_one(x, a)
        found.append(r)
        if a.csv:
            rows.append(table.row(r["kind"], x, r["data"], r["short"]))
        if not a.json:
            print(("" if len(found) == 1 else "\n\n") + (clean(x) + "\n" if r["wrong"] and len(paths) > 1 else "") + r["text"] + "\n\n" + r["closing"], flush=True)
            r["text"] = ""
    logs = [r["light"] for r in found if r["kind"] == "log"]
    left = f"Left out, because they aren't robot logs: {', '.join(clean(Path(x).name) for x in other[:12])}{f' and {len(other) - 12} more' if len(other) > 12 else ''}" if other else ""
    if a.json:
        out = [r["data"] for r in found]
        print(json.dumps(out[0] if len(out) == 1 else {"logs": out, "total": drove_total(logs)} if len(logs) == len(out) else out, indent=2))
        if left:
            print(left, file=sys.stderr)
    else:
        if len(logs) > 1:
            print("\n\n" + render_drove_total(logs))
        if len(found) > 1:
            same = len({Path(x).name for x in paths}) < len(paths)
            names = [clean(x if same else Path(x).name) for x in paths]
            wide = min(60, max(map(len, names)))
            print(f"\n\nIN SHORT, {len(found)} logs:\n" + "\n".join(f"  {n:<{wide}}  {r['short']}" for n, r in zip(names, found)))
        if left:
            print("\n" + left)
    if a.csv:
        table.write(a.csv, rows)
        print(clean(f"Table: {a.csv}, {len(rows)} log{'s' if len(rows) > 1 else ''}, {sum(not r['why_not_counted'] for r in rows)} counted. 'Seen' is the time that shows a person driving; 'at most' adds all the time in which nobody can tell. It isn't an intervention rate: prompts, resets and stops aren't in it."), file=sys.stderr)
    if unread:
        print(clean(f"NOT LOOKED AT: {len(unread)} other log(s) in the same folder, because it was read as one dataset: {', '.join(Path(x).name for x in unread[:12])}{' and others' if len(unread) > 12 else ''}. Give them by name, or as *.ulg"), file=sys.stderr if a.json else sys.stdout)
    if unread or any(r["wrong"] for r in found):
        return 2
    if any(r["doubtful"] for r in found):
        return 1
    codes = {r["code"] for r in found}
    return 1 if 1 in codes else max(codes, default=0)


def cmd_phone(a) -> int:
    from .phone import held_against, render_phone

    _named(a.log, a.recording)
    try:
        d = held_against(a.log, a.recording)
    except (ValueError, OSError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 2
    print(json.dumps(d, indent=2) if a.json else "\n".join([render_phone(d), "", *(_closing(x, None, None, a.argv) for x in (a.log, a.recording))]))
    return {"they agree": 0, "they disagree": 1}.get(d["answer"], 3)


def cmd_gen(a) -> int:
    there = next((x for x in (a.out, a.out + ".witness.json", a.out + ".pubkey.pem") if os.path.lexists(x)), None)
    if there:  # it may be a real recording, or a folder with anything in it
        print(clean(f"error: {there} is already there, and it would be deleted. Give a name that is free"), file=sys.stderr)
        return 2
    if a.defect and a.duration is not None:
        print("error: the defects sit at fixed times of the log, so --defect doesn't go with --duration", file=sys.stderr)
        return 2
    if a.scenario == "ros1-plain" and (a.defect or a.container != "mcap" or a.encoding != "json"):
        print("error: ros1-plain is one plain ROS 1 bag: --defect, --container and --encoding do nothing there", file=sys.stderr)
        return 2
    info = generate(a.out, a.scenario, a.defect, not a.no_witness, a.seed, a.duration, encoding=a.encoding, container=a.container, sign=not a.no_sign, key_type=a.key_type)
    print(json.dumps(info, indent=2))
    return 0


def cmd_stamp(a) -> int:
    """Ask a timestamp authority for a receipt on every witness head that has none, and write the file back."""
    from .receipts import request_receipt

    _named(a.witness)
    p = Path(a.witness)
    files = sorted(p.glob("*.json")) if p.is_dir() else [p]
    total = 0
    for f in files:
        try:
            w = json.loads(f.read_text(encoding="utf-8"))
        except ValueError:
            raise ValueError(f"{f} is not a witness file: it isn't JSON. The witness is the file that the recorder wrote beside the log (witness-<session>.json or <log>.witness.json)") from None
        if not isinstance(w, dict) or not isinstance(w.get("entries"), list):
            if p.is_dir():
                continue
            raise ValueError(f"{f} has no 'entries' list")
        n = 0
        for e in w["entries"]:
            if not isinstance(e, dict) or "link" not in e:
                continue
            if isinstance(e.get("rfc3161"), dict) and e["rfc3161"].get("tsr_der_hex") and not a.redo:
                continue
            try:
                e["rfc3161"] = request_receipt(e["link"], a.tsa)
            except (OSError, ValueError) as ex:  # unreachable authority, bad answer: say so, write nothing
                print(f"error: {f.name} seq {e.get('seq', '?')}: no receipt from {a.tsa}: {ex}", file=sys.stderr)
                if n:
                    f.write_text(json.dumps(w, indent=1), encoding="utf-8")
                    print(f"{f.name}: {n} receipt(s) written before the failure", file=sys.stderr)
                return 2
            n += 1
            print(f"{f.name}: seq {e.get('seq', '?')} receipt from {a.tsa}")
        if n:
            f.write_text(json.dumps(w, indent=1), encoding="utf-8")
        total += n
    print(f"{total} receipt(s) added")
    return 0


def cmd_profiles(a) -> int:
    for p in list_profiles():
        print(f"{p['name']:<22} {p['status']:<36} {p['title']}")
    return 0


def _demo_one(job) -> tuple[tuple, bool, str]:
    """one planted case: (its row, as expected?, the full report if it is wanted)"""
    outdir, c, encoding, gap, verbose = job
    tag = f"{c['scenario']}-{c['defect'] or 'clean'}" + ("" if c["witness"] else "-nowitness") + ("" if c["pubkey"] else "-nopubkey") + (f"-{c['point_at']}-alone" if c["point_at"] else "") + (f"-{c['container']}" if c["container"] != "mcap" else "") + (f"-{encoding}" if encoding == "cdr" else "")
    if c["scenario"] == "ros1-plain":
        out = str(outdir / f"{tag}.bag")
    elif c["container"] == "mcap":
        out = str(outdir / f"{tag}.mcap")
    else:
        out = str(outdir / tag)
    info = generate(out, c["scenario"], c["defect"], c["witness"], encoding=encoding if encoding != "ros1" else "json", container=c["container"])
    target = info.get("path") or info.get("bag")
    witness = info.get("witness") if c["witness"] else ""
    pubkey = info.get("pubkey") if c["pubkey"] and info.get("pubkey") else ""
    if c["point_at"] == "db3":
        target = str(next(Path(out).glob("*.db3")))
    rep = run(target, c["profile"], witness, gap, pubkey)
    found = rep.has(c["code"]) if c["code"] else True
    ok = found and rep.exit_code == c["exit"]
    row = (Path(target).name if c["point_at"] != "db3" else f"{Path(out).name}/{Path(target).name}", encoding, c["note"], c["code"] or "-", "yes" if found else "NO", rep.exit_code, "ok" if ok else "MISMATCH")
    return row, ok, render_text(rep) if verbose or (not ok and rep.error) else ""


def cmd_demo(a) -> int:
    from concurrent.futures import ProcessPoolExecutor

    outdir = Path(a.outdir)
    outdir.mkdir(parents=True, exist_ok=True)
    jobs = [(outdir, c, e, a.gap_seconds, a.verbose) for c in DEMO_CASES for e in c["encodings"] if a.encoding == "both" or e in (a.encoding, "ros1")]
    rows = []
    all_ok = True
    with ProcessPoolExecutor(max(1, min(8, (os.cpu_count() or 2) - 1))) as pool:
        for row, ok, text in pool.map(_demo_one, jobs):
            rows.append(row)
            all_ok &= ok
            print(f"\r{len(rows)} of {len(jobs)} logs checked", end="", file=sys.stderr, flush=True)
            if text:
                print(text)
                print("=" * 100)
    print("\r" + " " * 30 + "\r", end="", file=sys.stderr, flush=True)
    w = max(len(r[0]) for r in rows)
    print(f"{'log':<{w}}  {'enc':<5} {'planted / format':<58} {'expected finding':<26} {'found':<6} {'exit':<5} check")
    for r in rows:
        print(f"{r[0]:<{w}}  {r[1]:<5} {r[2][:58]:<58} {r[3]:<26} {r[4]:<6} {r[5]:<5} {r[6]}")
    print()
    print(f"{len(rows)} cases, {'all as expected' if all_ok else 'MISMATCHES above'}. Logs and witness files are in {outdir}")
    return 0 if all_ok else 1


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(prog="quaill", description="Checks a robot's log (MCAP, rosbag2 directory, .db3, ROS 1 .bag): who was in control, was anything changed, is anything missing. 'quaill drove' also reads flight logs (PX4, ArduPilot, DJI) and robot-arm datasets, one or a folder of them.")
    p.add_argument("--version", action="version", version=f"quaill-records {__version__}")
    sub = p.add_subparsers(dest="cmd", required=True)

    v = sub.add_parser("verify", help="check one log and print a report")
    v.add_argument("log", help="robot.mcap | bag_dir/ | robot.db3 | robot.bag | *.zstd")
    v.add_argument("--profile", default="auto", help="profile name or path; 'none' for built-in checks only (default: quaill-control for a log with Quaill Records channels, none for an ordinary log)")
    v.add_argument("--witness", default=None, help="witness file, or a directory of per-session witness files (default: <log>.witness.json, <bag_dir>/witness.json or <bag_dir>/witness/ if present; '' for none)")
    v.add_argument("--pubkey", default=None, help="the device's public key to check link signatures against: Ed25519 or ECDSA P-256, as PEM or hex (the type is read from the key) (default: <log>.pubkey.pem or <bag_dir>/device.pubkey.pem if present; '' for none)")
    v.add_argument("--tsa-cert", default=None, help="the timestamp authority's certificate (PEM or DER) to check RFC 3161 receipts against, instead of the one embedded in each receipt")
    v.add_argument("--map", default=None, help="a JSON file that points the profile's items and events at this fleet's own topics and field names (see quaill/profiles/MAPPING.md)")
    v.add_argument("--claims", default=None, help="who was driving according to somebody, held against the log's own commands. A CSV file with the first line from,to,who and then lines such as 0:00,1:30,autonomous (who: human, autonomous, nobody or unknown), or the same as JSON or a JSONL event log")
    v.add_argument("--setup", default=None, metavar="FILE", help="what you know about this robot's topics (see: quaill setup)")
    v.add_argument("--json", action="store_true", help="print JSON instead of text")
    v.add_argument("--out", default=None, help="also write the JSON report here")
    v.add_argument("--gap-seconds", type=_seconds, default=2.0, help="silence longer than this is a gap (default 2.0)")
    v.set_defaults(fn=cmd_verify)

    wq = sub.add_parser("who", help="who was in control at a given time")
    wq.add_argument("log")
    wq.add_argument("--at", required=True, help="time: '5:30' or '330' (from log start) or ISO-8601")
    wq.add_argument("--witness", default=None)
    wq.add_argument("--gap-seconds", type=_seconds, default=2.0)
    wq.set_defaults(fn=cmd_who)

    dr = sub.add_parser("drove", help="when was a person driving? For an ordinary log, worked out from the commands themselves")
    dr.add_argument("log", nargs="+", help="one or more, a folder of them, or a name with * in it: a LeRobot dataset folder (arm recordings) | a PX4 (.ulg), ArduPilot (.bin) or DJI app (.txt) flight log | robot.mcap | bag_dir/ | robot.db3 | robot.bag | *.zstd")
    dr.add_argument("--json", action="store_true", help="print JSON instead of text")
    dr.add_argument("--commands", action="append", default=[], metavar="TOPIC", help="this topic steers the robot, in a message type of your own; may be given several times (ROS logs only)")
    dr.add_argument("--setup", default=None, metavar="FILE", help="what you know about this robot's topics: which one reaches the motors, which ones a person or software writes (see: quaill setup; ROS logs only)")
    dr.add_argument("--said", choices=["autonomous", "person"], help="somebody's word for the whole run: does the log fit it? Exit code 0 yes, 1 no, 3 nothing against it or can't tell")
    dr.add_argument("--csv", default="", metavar="FILE", help="also write a table with one row for each log: time driven, a person seen, software seen, can't tell")
    dr.add_argument("--strict", action="store_true", help="exit code 1 when the log contradicts itself, is damaged or probably misses readings. Without it, 0 only means that the file was read")
    dr.set_defaults(fn=cmd_drove)

    su = sub.add_parser("setup", help="write the questions about one robot, to answer once and use with every later log of it")
    su.add_argument("log", help="any ROS log of that robot")
    su.add_argument("--out", default=None, help="write them here (default: print them)")
    su.set_defaults(fn=cmd_setup)

    ph = sub.add_parser("phone", help="hold a log against the gyroscope recording of a phone that rode along on the robot")
    ph.add_argument("log")
    ph.add_argument("recording", help="the table (.csv) or .zip that the phone app exported, with a time column and three gyroscope columns")
    ph.add_argument("--json", action="store_true")
    ph.set_defaults(fn=cmd_phone)

    g = sub.add_parser("gen", help="write a synthetic test log (reference/example recorder)")
    g.add_argument("out", help="file path for mcap/.bag, directory path for rosbag2 containers")
    g.add_argument("--scenario", default="delivery", choices=sorted(SCENARIOS) + ["ros1-plain"])
    g.add_argument("--defect", default=None, help="planted defect; see 'quaill defects'")
    g.add_argument("--no-witness", action="store_true")
    g.add_argument("--seed", type=int, default=1)
    g.add_argument("--duration", type=_seconds, default=None, help="seconds (default 600 for delivery, 300 for the two vehicle scenarios, 60 for ros1-plain); not together with --defect")
    g.add_argument("--encoding", default="json", choices=["json", "cdr"], help="cdr writes real ros2msg schemas and CDR bytes like rosbag2 (delivery scenario only)")
    g.add_argument("--container", default="mcap", choices=sorted(CONTAINERS), help="see 'quaill defects' for descriptions")
    g.add_argument("--no-sign", action="store_true", help="do not sign links with the demo device key")
    g.add_argument("--key-type", default="ed25519", choices=["ed25519", "p256"], help="type of the demo device key: ed25519 (default) or p256 (ECDSA P-256, what secure elements and TPMs sign with)")
    g.set_defaults(fn=cmd_gen)

    d = sub.add_parser("demo", help="generate every test case and check each one")
    d.add_argument("outdir")
    d.add_argument("--verbose", action="store_true", help="print every full report")
    d.add_argument("--gap-seconds", type=float, default=2.0)
    d.add_argument("--encoding", default="both", choices=["json", "cdr", "both"])
    d.set_defaults(fn=cmd_demo)

    st = sub.add_parser("stamp", help="add RFC 3161 receipts from a timestamp authority to a witness file's heads")
    st.add_argument("witness", help="witness file, or a directory of per-session witness files")
    st.add_argument("--tsa", default="https://freetsa.org/tsr", help="timestamp authority URL (default: freetsa.org, a public test TSA)")
    st.add_argument("--redo", action="store_true", help="request a new receipt even for heads that already have one")
    st.set_defaults(fn=cmd_stamp)

    pr = sub.add_parser("profiles", help="list the rule sets this checker can load")
    pr.set_defaults(fn=cmd_profiles)

    dl = sub.add_parser("defects", help="list the defects and containers the generator can produce")
    dl.set_defaults(fn=lambda a: (print("\n".join(f"{s:<16} {k:<24} {v}" for s, ds in SCENARIOS.items() for k, v in ds.items())), print(), print("\n".join(f"{'container':<16} {k:<24} {v}" for k, v in CONTAINERS.items())), 0)[-1])

    for s in (sys.stdout, sys.stderr):  # Windows writes files in an alphabet of 256 letters otherwise, and stops at the first name that has others
        if hasattr(s, "reconfigure"):
            s.reconfigure(errors="backslashreplace", **({} if s.isatty() or os.environ.get("PYTHONIOENCODING") else {"encoding": "utf-8"}))
    argv = sys.argv[1:] if argv is None else list(argv)
    if not argv:  # not 0: a script whose list of logs came out empty has checked nothing
        print("Who was driving, by the log itself:      quaill robot.mcap\nWas a sealed log changed, is a part gone: quaill verify robot.mcap\nEverything else:                         quaill --help")
        return 2
    if argv[0] not in sub.choices and not argv[0].startswith("-") and (Path(argv[0]).exists() or any(c in argv[0] for c in "*?[./\\")):
        argv = ["drove", *argv]
    a = p.parse_args(argv)
    a.argv = argv
    try:
        return a.fn(a)  # --witness "" means: do not look for a default witness file
    except KeyboardInterrupt:
        print("stopped", file=sys.stderr)
        return 130
    except Exception as e:
        if os.environ.get("QUAILL_TRACEBACK"):
            raise
        print(clean(f"error: {_trouble(e)}"), file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
