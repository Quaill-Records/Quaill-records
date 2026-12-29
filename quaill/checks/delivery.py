"""Is a LeRobot dataset the one it says it is? Its own list of episodes, the rows that came, the videos' frame counts and the time column are held against each other.

Nothing here is a guess about movement: these are counts that must agree. Videos are not decoded, only their table of contents is read.
Files that are named but not here are counted apart: often only a part of a dataset was downloaded."""
from __future__ import annotations

import json
import math
import re
import struct
from pathlib import Path

from ..mp4 import NotMp4, contents

FAR = 0.02  # a rate this far from the stated one is another rate
FEW = 2  # a video may end this many pictures early or late
PATH = re.compile(r"(?:[^{}]|\{(?:video_key|(?:chunk_index|file_index|episode_chunk|episode_index)(?::0?\d{1,2}d)?)\})+")  # the only blanks a video path may have
CLOSE = 1e-4  # stored figures fit their rows this well
MOVED, WHAT = ("observation.state", "action"), ("min", "max", "mean")


def _number(x) -> int | None:
    try:
        return int(x)
    except (TypeError, ValueError, OverflowError):
        return None


def listed(p: Path, torn: list | None = None) -> tuple[list[dict], bool]:
    """the dataset's own list of episodes, and whether it was found. torn: gets the parts of it that can't be read"""
    torn = [] if torn is None else torn
    out: list[dict] = []
    old = p / "meta" / "episodes.jsonl"
    if old.is_file():
        for line in old.read_text(encoding="utf-8", errors="replace").splitlines():
            try:
                r = json.loads(line)
            except (ValueError, RecursionError):
                r = None
            if isinstance(r, dict) and _number(r.get("episode_index")) is not None:
                out.append(r)
            elif line.strip():
                torn.append("a line of meta/episodes.jsonl")
        return out, bool(out)
    if not (p / "meta" / "episodes").is_dir():
        return out, False
    import pyarrow as pa
    import pyarrow.parquet as pq

    for f in sorted((p / "meta" / "episodes").rglob("*.parquet")):
        try:
            want = [n for n in pq.read_schema(f).names if n in ("episode_index", "length") or re.fullmatch(r"videos/.+/(chunk_index|file_index|from_timestamp|to_timestamp)", n)]
            out += [r for r in pq.read_table(f, columns=want).to_pylist() if _number(r.get("episode_index")) is not None]
        except (OSError, pa.ArrowException, ValueError, KeyError):
            torn.append(f.relative_to(p).as_posix())
            continue
    return out, bool(out)


def _videos(p: Path, info: dict, rows: list[dict]) -> dict[Path, list[tuple[int, int]]]:
    """{video file: [(episode, its frames)]}, as the dataset says"""
    keys = [k for k, v in (info["features"] if isinstance(info.get("features"), dict) else {}).items() if isinstance(v, dict) and v.get("dtype") == "video"]
    form, size, out = info.get("video_path"), _number(info.get("chunks_size")) or 1000, {}
    if not isinstance(form, str) or size < 1 or not PATH.fullmatch(form):
        return {}
    for r in rows:
        e, n = _number(r["episode_index"]), _number(r.get("length"))
        if n is None:
            continue
        for k in keys:
            c, f = _number(r.get(f"videos/{k}/chunk_index")), _number(r.get(f"videos/{k}/file_index"))
            try:
                rel = form.format(video_key=k, chunk_index=c if c is not None else 0, file_index=f if f is not None else 0, episode_chunk=e // size, episode_index=e)
            except (KeyError, IndexError, ValueError, TypeError, AttributeError):
                return {}
            if ".." in rel or ":" in rel or rel.startswith(("/", "\\")):
                return {}
            if f is not None or "episode_index" in form:
                out.setdefault(p / rel, []).append((e, n))
    return out


def misplaced(rows: list[dict]) -> dict[int, tuple[str, int]]:
    """{episode: (camera, the other episode)} where two episodes are said to lie at the same place of one video"""
    at: dict = {}
    for r in rows:
        for k in r:
            if k.startswith("videos/") and k.endswith("/from_timestamp"):
                c = k[7 : -len("/from_timestamp")]
                a, b = r[k], r.get(f"videos/{c}/to_timestamp")
                if isinstance(a, float) and isinstance(b, float) and math.isfinite(b - a) and b > a:
                    at.setdefault((c, r.get(f"videos/{c}/chunk_index"), r.get(f"videos/{c}/file_index")), []).append((a, b, _number(r["episode_index"])))
    out: dict = {}
    for (c, *_), v in at.items():
        v.sort()
        for (a, b, e), (x, y, o) in zip(v, v[1:]):
            if e != o and min(b, y) - x > 0.5 * min(b - a, y - x):
                out.setdefault(o, (c, e))
    return out


def spans(rows: list[dict], fps: float) -> dict[str, list[tuple[int, int, int]]]:
    """{camera: [(episode, pictures between its start and end in the video, its frames)]} where they differ. Only newer datasets keep several
    episodes in one video and say where each starts."""
    out: dict = {}
    for r in rows if fps else ():
        e, n = _number(r["episode_index"]), _number(r.get("length"))
        for k in r:
            if n is not None and k.startswith("videos/") and k.endswith("/from_timestamp"):
                a, b = r[k], r.get(k[: -len("from_timestamp")] + "to_timestamp")
                if isinstance(a, float) and isinstance(b, float) and math.isfinite(b - a) and abs((b - a) * fps - n) > FEW:
                    out.setdefault(k[7 : -len("/from_timestamp")], []).append((e, round((b - a) * fps), n))
    return out


def _seconds(t: list[float], fps: float) -> list[float]:
    """some datasets count in thousandths, millionths or billionths of a second"""
    mean = (t[-1] - t[0]) / (len(t) - 1)
    unit = next((u for u in (1e3, 1e6, 1e9) if fps and 0.5 < mean * fps / u < 2), 1)
    return [x / unit for x in t] if unit > 1 else t


def _computed(t: list[float], fps: float) -> bool:
    """is it only the frame number divided by the rate, written out in full, or rounded or cut to so many digits?"""
    if all(abs(x - t[0] - i / fps) < 2e-4 + 2e-7 * abs(x) for i, x in enumerate(t)):
        return True
    near = lambda x: 1e-6 + 2e-7 * abs(x)
    return any(all(abs(x - t[0] - cut(i / fps * d + 1e-6) / d) < near(x) for i, x in enumerate(t)) for d in (100, 1000) for cut in (round, math.floor))


def clocks(times: dict[int, list[float]], fps: float) -> dict:
    """the time column, episode by episode. {"back": [episode], "gaps": {episode: [(frame, seconds)]}, "rate": {episode: rate}, "made_up": bool,
    "coarse": [episode whose time was stored with too few digits to say anything], "agrees": how many run at the stated rate}"""
    back, gaps, rate, exact, coarse, agrees = [], {}, {}, 0, [], 0
    for e, t in times.items():
        if len(t) < 3 or not all(isinstance(x, (int, float)) and math.isfinite(x) for x in t):
            continue
        if max(map(abs, t)) * 2 ** -23 > 0.2 / (fps or 30) and all(x == struct.unpack("f", struct.pack("f", x))[0] for x in t if abs(x) < 1e38) and len(set(t)) < len(t):  # seconds since 1970 in 32 bits: they move in steps of two minutes
            coarse.append(e)
            continue
        t = _seconds(t, fps)
        steps = [b - a for a, b in zip(t, t[1:])]
        if any(s <= 0 for s in steps):
            back.append(e)
            continue
        usual = sorted(steps)[len(steps) // 2]
        most = 1.6 * max(usual, math.fsum(steps) / len(steps))
        even = [s for s in steps if s <= most]
        mean = math.fsum(even) / len(even)  # a clock that only counts in steps of 10 ms shows 30 and 40: the middle one says 33 a second, all of them say 30
        if fps and abs(1 / usual / fps - 1) > FAR and abs(1 / mean / fps - 1) > FAR:
            rate[e] = 1 / mean
        else:
            agrees += 1
        usual = max(usual, mean)
        g = [(i, s) for i, s in enumerate(steps) if s > 1.6 * usual and s > usual + 1e-3]
        if g:
            gaps[e] = g
        exact += bool(fps) and _computed(t, fps)
    return {"back": back, "gaps": gaps, "rate": rate, "made_up": bool(times) and exact > 0.9 * len(times), "coarse": coarse, "agrees": agrees}


def figures(p: Path) -> dict[int, dict[str, dict[str, list]]]:
    """{episode: {column: {"min", "max", "mean"}}}, as the recording software stored them beside the rows"""
    out: dict = {}
    old = p / "meta" / "episodes_stats.jsonl"
    if old.is_file():
        for line in old.read_text(encoding="utf-8", errors="replace").splitlines():
            try:
                r = json.loads(line)
            except (ValueError, RecursionError):
                continue
            e, s = (_number(r.get("episode_index")), r.get("stats")) if isinstance(r, dict) else (None, None)
            if e is not None and isinstance(s, dict):
                out[e] = {c: {w: s[c].get(w) for w in WHAT} for c in MOVED if isinstance(s.get(c), dict)}
        return out
    if not (p / "meta" / "episodes").is_dir():
        return out
    import pyarrow as pa
    import pyarrow.parquet as pq

    for f in sorted((p / "meta" / "episodes").rglob("*.parquet")):
        try:
            names = pq.read_schema(f).names
            have = [c for c in MOVED if all(f"stats/{c}/{w}" in names for w in WHAT)]
            if have and "episode_index" in names:
                for r in pq.read_table(f, columns=["episode_index", *(f"stats/{c}/{w}" for c in have for w in WHAT)]).to_pylist():
                    if (e := _number(r["episode_index"])) is not None:
                        out[e] = {c: {w: r[f"stats/{c}/{w}"] for w in WHAT} for c in have}
        except (OSError, pa.ArrowException, ValueError, KeyError):
            continue
    return out


def _rounding(v, average: bool) -> float:
    """how far a stored figure may lie beside its rows only because one of the two was rounded: the rows to so many digits or to 16 bits after the figure
    was made, or the average, which recording software adds up in 32 bits, row by row"""
    far = max(map(abs, v))
    own = sorted(set(v))
    grid = min((b - a for a, b in zip(own, own[1:])), default=0.0)  # the rows lie on steps of this size
    half = far * 2 ** -11 if len(own) > 1 and all(abs(x) < 65504 and struct.unpack("e", struct.pack("e", x))[0] == x for x in own) and any(x != round(x) for x in own) else 0.0
    grid = grid if own != [round(x) for x in own] else 0.0  # whole numbers may be what the sensor counts
    return max(2 * grid / len(v) ** 0.5 if average else 0.51 * grid, half, 3e-8 * len(v) * far * 1.5 if average else 0.0)


def altered(stored: dict, columns: dict[str, list], episodes: list[int]) -> dict:
    """Are the rows still the ones the stored figures were made from? {"compared": how many episodes, "episodes": {episode: what doesn't fit}}.
    Somebody who works the figures out again after a change isn't found, nor is a change that keeps all three."""
    out: dict = {"compared": 0, "episodes": {}}
    where: dict[int, list[int]] = {}
    for i, e in enumerate(episodes) if stored else ():
        where.setdefault(e, []).append(i)
    for e, at in where.items():
        compared = False
        for c, s in (stored.get(e) or {}).items():
            rows = [columns[c][i] for i in at] if c in columns else []
            if not rows or not rows[0] or len({len(r) for r in rows}) > 1 or not all(isinstance(s[w], list) and all(isinstance(x, (int, float)) and math.isfinite(x) for x in s[w]) for w in WHAT):
                continue
            wide = len(rows[0])
            if any(len(s[w]) != wide for w in WHAT):
                compared = True
                out["episodes"].setdefault(e, f"{c} has {wide} columns, its stored figures have {len(s['min'])}")
                continue
            by = list(zip(*rows))
            if not all(math.isfinite(x) for v in by for x in v):
                continue
            compared, worst = True, (0.0, "")
            for j, v in enumerate(by):
                low, high = min(v), max(v)
                for w, name, real in (("min", "lowest", low), ("max", "highest", high), ("mean", "average", math.fsum(v) / len(v))):
                    off = abs(s[w][j] - real)
                    if off > CLOSE * max(abs(real), 1) and off / max(high - low, 1e-9) > worst[0] and off > _rounding(v, w == "mean"):
                        worst = (off / max(high - low, 1e-9), f"the {name} value of {c} {j + 1} is stored as {s[w][j]:.5g}, its rows say {real:.5g}")
            if worst[1]:
                out["episodes"].setdefault(e, worst[1])
        out["compared"] += compared
    return out


def delivery(path: str, info: dict, came: dict[int, int], times: dict[int, list[float]], numbers: dict[int, list[int]], broken: int = 0) -> dict:
    """came: rows per episode; times and numbers: its time and frame_index columns"""
    p, fps = Path(path), info.get("fps")
    fps = float(fps) if isinstance(fps, (int, float)) and math.isfinite(fps) and fps > 0 else 0.0
    torn: list[str] = []
    rows, found = listed(p, torn)
    want = {_number(r["episode_index"]): _number(r.get("length")) for r in rows}
    out: dict = {"listed": len(want) if found else None, "came": len(came), "stated": _number(info.get("total_episodes")), "stated_frames": _number(info.get("total_frames")), "frames": sum(came.values())}
    out["absent"] = sorted(e for e in want if e not in came)
    out["extra"] = sorted(e for e in came if e not in want) if found and not torn else []  # it may stand in the part that can't be read
    out["torn"] = torn
    out["length"] = {e: (n, want[e]) for e, n in came.items() if want.get(e) is not None and want[e] != n} if not broken else {}
    out["skips"] = {e: k for e, v in numbers.items() if all(isinstance(x, (int, float)) for x in v) and (k := [i for i, (a, b) in enumerate(zip(v, v[1:])) if b != a + 1])}
    out["clock"] = clocks(times, fps)
    out["spans"] = spans(rows, fps)
    out["misplaced"] = misplaced(rows)
    whole = not found and not torn or set(want) == set(range(len(want))) and out["stated"] in (None, len(want))  # part of a list says too little about a video that several episodes share
    ends: dict = {}
    for r in rows:
        for k, x in r.items():
            if k.startswith("videos/") and k.endswith("/to_timestamp") and isinstance(x, float) and math.isfinite(x):
                ends[k[7 : -len("/to_timestamp")], _number(r["episode_index"])] = x
    out["beyond"] = {}
    if not rows and not broken:  # the list wasn't delivered: count the videos against the rows that came
        rows = [{"episode_index": e, "length": n} for e, n in came.items()]
    seen, off, bad, gone, uneven = 0, [], [], 0, []
    for f, eps in sorted(_videos(p, info, rows).items()):
        if not f.is_file():
            gone += 1
            continue
        name = f.relative_to(p).as_posix()
        try:
            with f.open("rb") as h:
                v = contents(h, f.stat().st_size)
        except (NotMp4, OSError) as e:
            bad.append((name, str(e) if isinstance(e, NotMp4) else "can't be opened"))
            continue
        seen += 1
        need = sum(n for _, n in eps)
        if fps and v["seconds"]:
            for c in {c for c, _ in ends if c in name.split("/")}:
                for e, _ in eps:
                    if (z := ends.get((c, e))) is not None and z > v["seconds"] + 1.5 * FEW / fps:
                        out["beyond"].setdefault(e, (c, z, v["seconds"]))
        if abs(v["frames"] - need) > FEW and (whole or "episode_index" in str(info.get("video_path"))):
            off.append((name, v["frames"], need, [e for e, _ in eps]))
        if fps and v["seconds"] and abs(v["frames"] / v["seconds"] / fps - 1) > FAR:
            uneven.append((name, v["frames"] / v["seconds"]))
    out |= {"videos": seen, "videos_off": off, "videos_bad": bad, "videos_absent": gone, "videos_rate": uneven}
    return out


def faults(x: dict | None) -> dict[int, list[tuple[str, str]]]:
    """{episode: [(kind, what)]} of the counts that don't agree: "list" the dataset's list and its rows, "video" a video and its rows, "clock" the time column, "stored" the rows and the figures stored with them"""
    out: dict[int, list] = {}
    if not x:
        return out

    def say(e, kind, what):
        out.setdefault(e, []).append((kind, what))

    for e, (n, m) in x["length"].items():
        say(e, "list", f"{n} frames came, {m} are listed")
    for e in x["extra"]:
        say(e, "list", "isn't in the dataset's own list")
    for e, k in x["skips"].items():
        say(e, "list", f"the frame numbers skip in {len(k)} place{'s' if len(k) > 1 else ''}, first after row {k[0]}")
    for e in x["clock"]["back"]:
        say(e, "clock", "its time stands still or runs back")
    for e, g in x["clock"]["gaps"].items():
        say(e, "clock", f"its time jumps in {len(g)} place{'s' if len(g) > 1 else ''}, first {g[0][1]:.2f} s after frame {g[0][0]}")
    for e, r in x["clock"]["rate"].items():
        say(e, "clock", f"its time column says {r:.4g} frames a second")
    for e, w in (x.get("altered") or {"episodes": {}})["episodes"].items():
        say(e, "stored", w)
    worst: dict[int, tuple] = {}
    for camera, v in x["spans"].items():
        for e, have, need in v:
            if e not in worst or abs(have - need) > abs(worst[e][1] - worst[e][2]):
                worst[e] = (camera, have, need)
    for name, have, need, eps in x["videos_off"]:
        if len(eps) == 1 and eps[0] not in worst:
            worst[eps[0]] = (name, have, need)
    for e, (camera, have, need) in worst.items():
        say(e, "video", f"{camera} has {have} pictures for {need} frames")
    for e, (camera, o) in (x.get("misplaced") or {}).items():
        say(e, "video", f"its place in the video of {camera} is also episode {o}'s")
    for e, (camera, z, s) in (x.get("beyond") or {}).items():
        say(e, "video", f"its place in the video of {camera} ends at {z:.1f} s, and the video at {s:.1f} s")
    return out


HEADS = {"list": "THE FRAMES DON'T FIT THE DATASET'S OWN LIST", "video": "VIDEO AND DATA DON'T HAVE THE SAME LENGTH", "clock": "THE TIME COLUMN DOESN'T RUN EVENLY AT THE STATED RATE", "stored": "THE ROWS AREN'T THE ONES THEIR STORED FIGURES WERE MADE FROM"}


def delivery_lines(d: dict) -> list[str]:
    x = d.get("delivery")
    if not x:
        return []
    F, L = faults(x), []
    if x.get("torn"):
        L.append(f"{len(x['torn'])} part(s) of the dataset's own list can't be read: {', '.join(dict.fromkeys(x['torn'][:20]))}. An episode that isn't in the rest of it isn't named here.")
    if (x.get("clock") or {}).get("coarse"):
        L.append(f"The time column of {len(x['clock']['coarse'])} episode(s) was stored with too few digits: it can't show the rate, or a gap.")
    if x["absent"]:
        L.append(f"{len(x['absent'])} of the {x['listed']} episodes in the dataset's list aren't here. Were only some of its files downloaded?")
    elif x["listed"] and x["stated"] is not None and x["stated"] != x["listed"]:
        L.append(f"The dataset states {x['stated']} episodes, but lists {x['listed']}.")
    for kind, head in HEADS.items():
        hit = {e: next(w for k, w in v if k == kind) for e, v in F.items() if any(k == kind for k, _ in v)}
        if hit:
            L.append(f"{head} in {len(hit)} episode(s): " + "; ".join(f"episode {e}: {w}" for e, w in sorted(hit.items())[:6]) + (f"; and {len(hit) - 6} more." if len(hit) > 6 else "."))
    W = sorted((x.get("writers") or {}).items(), key=lambda w: len(w[1]))
    if len(W) > 1:
        L.append(f"Its data files were written by {len(W)} different programs or versions, so some may have been replaced or added later: " + "; ".join(f"{len(f)} by {str(w)[:80]}" + (f" ({', '.join(f[:3])})" if len(f) < 4 else "") for w, f in W[:4]) + ".")
    for name, have, need, eps in x["videos_off"]:
        if len(eps) > 1:
            L.append(f"{name} holds {have:,} pictures; its {len(eps)} episodes have {need:,} frames.")
    if x["videos_bad"]:
        L.append(f"{len(x['videos_bad'])} video(s) can't be read: " + "; ".join(f"{n}: {w}" for n, w in x["videos_bad"][:5]) + ".")
    if x["videos_rate"]:
        L.append(f"{len(x['videos_rate'])} video(s) run at another rate than stated: " + "; ".join(f"{n}: {r:.4g} pictures a second" for n, r in x["videos_rate"][:5]) + ".")
    return ["", *L] if L else []
