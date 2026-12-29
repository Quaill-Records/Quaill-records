"""One row for each log: `quaill drove LOG... --csv FILE`.

A share of driving is easily read as more than the log shows. So there are two: what was seen, and what it can be at most, with all the time
added in which nobody can tell. For an ordinary robot log that second number is nearly always 1: its commands can show a person, never that
there was none. A flight log names its modes, so there the two are close.
"""
from __future__ import annotations

import csv
import io
from datetime import datetime, timezone
from pathlib import Path

COLUMNS = ("log", "kind", "recorded_utc", "log_s", "driven_s", "person_s_seen", "software_s_seen", "cant_tell_s", "person_share_seen", "person_share_at_most", "person_stretches_seen", "counted_by", "why_not_counted", "in_short", "sha256")


def _cell(x) -> str:
    """a name that a spreadsheet would take for a formula is written as text"""
    if x is None:
        return ""
    if isinstance(x, float):
        return f"{x:.3f}"
    s = "".join(c if c.isprintable() else " " for c in str(x))
    return "'" + s if s[:1] in ("=", "+", "-", "@") else s


def row(kind: str, path: str, data: dict, short: str = "") -> dict:
    """data: what `drove --json` gives for this log; short: the headline of its report"""
    r = dict.fromkeys(COLUMNS) | {"log": path, "kind": {"log": "robot log", "flight": "flight log", "dataset": "arm dataset"}[kind], "in_short": short, "sha256": data.get("sha256")}
    if data.get("error"):
        return r | {"why_not_counted": f"can't be read: {data['error']}"}
    if kind == "dataset":
        return r | {"why_not_counted": "episodes, not driving: see quaill drove for this one"}
    flight = kind == "flight"
    start = (data.get("plain") or {}).get("start", 0) if flight else data["start_ns"]
    if start > 10**18:  # a clock that was never set begins in 1970
        r["recorded_utc"] = datetime.fromtimestamp(start // 10**9, timezone.utc).strftime("%Y-%m-%d %H:%M:%S")
    if flight:
        whole, person, software = data["motors_on_ns"], data["person_ns"], data["autopilot_ns"] + data["other_computer_ns"]
        r["counted_by"] = "the flight log's own modes, motors on"
    else:
        r["log_s"] = (data["end_ns"] - data["start_ns"]) / 1e9
        n = data["numbers"]
        if not n:
            return r | {"why_not_counted": "has its own control reports: see quaill verify" if data["control_reports"] else "doesn't show when the robot was being driven"}
        whole, person, software = n["driving_ns"], n["person_ns"], 0
        r["person_stretches_seen"], r["counted_by"] = n["takeovers"], "traces of a person in the commands"
    if not whole:
        return r | {"counted_by": None, "why_not_counted": "the motors were never on"}
    return r | {"driven_s": whole / 1e9, "person_s_seen": person / 1e9, "software_s_seen": software / 1e9, "cant_tell_s": max(0, whole - person - software) / 1e9, "person_share_seen": person / whole, "person_share_at_most": min(1.0, max(0, whole - software) / whole)}


def writable(to: str) -> str:
    """why this file can't be written, or nothing. Only a table of the same kind is written over"""
    p = Path(to)
    if p.is_dir() or not p.absolute().parent.is_dir():
        return f"{to} is a folder" if p.is_dir() else f"there is no folder {p.absolute().parent}"
    if p.exists():
        with p.open("rb") as f:
            if f.read(400).removeprefix(b"\xef\xbb\xbf").split(b"\n")[0].strip() != ",".join(COLUMNS).encode():
                return f"{to} exists and isn't a table that quaill wrote, so it was left as it is"
    return ""


def write(to: str, rows: list[dict]) -> None:
    f = io.StringIO()
    w = csv.writer(f, lineterminator="\n")
    w.writerow(COLUMNS)
    w.writerows([_cell(r[c]) for c in COLUMNS] for r in rows)
    Path(to).write_text(f.getvalue(), encoding="utf-8-sig", newline="\n")
