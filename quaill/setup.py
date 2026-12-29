"""What somebody who knows the robot says about it, once, so that the checker needn't guess (drove LOG --setup robot.json).

Which topic reaches the motors, which ones a person steers with, which ones software writes: a log doesn't say, and names mislead. The file
holds the answers. They are somebody's word, not evidence: a report that used them names the file and its hash, lists what it was told, and says
so where the log speaks against it. "quaill setup LOG" writes a file with the questions for the topics that a log really has."""
from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass, field
from pathlib import Path

from .checks.owncmd import candidates
from .checks.trace import COMMAND_TYPES
from .mcapio import QUAILL_TOPICS

TOPICS = {
    "motors": "The topic whose commands really reach the motors. With this, a joystick that the robot ignored isn't counted as driving.",
    "person": "Topics that only a person steers with (a joystick node, a web page, a remote station).",
    "software": "Topics that only software writes, whatever their name or the spacing of their numbers says.",
    "own_commands": "Topics that steer the robot in a message type of your own.",
}
BATCH = {
    "rate": "How many readings a second you were promised (a number).",
    "sent_commands": "Were you promised the commands that were sent to the arm, and not only where it was? (true or false)",
}
MOST = 200_000  # bytes: it is a page of answers


@dataclass
class Setup:
    path: str
    sha256: str
    robot: str = ""
    motors: list[str] = field(default_factory=list)
    person: list[str] = field(default_factory=list)
    software: list[str] = field(default_factory=list)
    own_commands: list[str] = field(default_factory=list)
    batch: dict = field(default_factory=dict)

    @property
    def topics(self) -> list[str]:
        return list(dict.fromkeys(self.motors + self.person + self.software + self.own_commands))

    def absent(self, counts) -> list[str]:
        """topics it names that this log doesn't have: a typo, or a robot that was changed since"""
        return [t for t in self.topics if t not in counts]

    def told(self) -> list[str]:
        one = lambda v: ", ".join(v)
        out = []
        if self.motors:
            out.append(f"{one(self.motors)} {'reaches' if len(self.motors) == 1 else 'reach'} the motors")
        if self.person:
            out.append(f"only a person steers with {one(self.person)}")
        if self.software:
            out.append(f"only software writes {one(self.software)}")
        if self.own_commands:
            out.append(f"{one(self.own_commands)} {'steers' if len(self.own_commands) == 1 else 'steer'} the robot in a message type of its own")
        return out

    def to_dict(self) -> dict:
        return {"file": Path(self.path).name, "sha256": self.sha256, "robot": self.robot or None, **{k: getattr(self, k) for k in TOPICS}}

    def words(self) -> str:
        t = self.told()
        name = f" for {self.robot}" if self.robot else ""
        return f"Setup file{name}: {Path(self.path).name}, SHA-256 {self.sha256}. " + (f"It says: {'; '.join(t)}. That is somebody's word, and this report relies on it." if t else "It says nothing about the topics yet.")


def _topic(t: str) -> str:
    return t if t.startswith("/") else "/" + t


def _once(pairs) -> dict:
    """a key that stands twice: only the last would count, and nobody would see that the first was lost"""
    names = [k for k, _ in pairs]
    if twice := next((k for k in names if names.count(k) > 1 and not k.startswith("_")), None):
        raise ValueError(f"{twice!r} stands there twice, and only one can count")
    return dict(pairs)


def load_setup(path: str) -> Setup:
    raw = Path(path).read_bytes()
    if len(raw) > MOST:
        raise ValueError(f"{path} is too large for a setup file")
    try:
        d = json.loads(raw.decode("utf-8-sig"), object_pairs_hook=_once)
    except (ValueError, RecursionError) as e:
        raise ValueError(f"the setup file {path} can't be used as JSON: {e}") from None
    if not isinstance(d, dict):
        raise ValueError(f"the setup file {path} should be one JSON object with the keys {', '.join(['robot', *TOPICS, 'batch'])}")
    odd = [k for k in d if k not in ("robot", *TOPICS, "batch") and not k.startswith("_")]
    if odd:  # a typo must not end in an answer that silently left the word out
        raise ValueError(f"the setup file {path} has a key that nothing reads: {odd[0]!r}. It may have {', '.join(['robot', *TOPICS, 'batch'])}, and notes under names that begin with _")
    s = Setup(str(path), hashlib.sha256(raw).hexdigest(), robot=d.get("robot") or "")
    if not isinstance(s.robot, str):
        raise ValueError(f"in the setup file {path}, robot should be a name")
    for k in TOPICS:
        v = [] if d.get(k) in (None, "") else d[k]
        v = [v] if isinstance(v, str) else v
        if not isinstance(v, list) or not all(isinstance(x, str) and x.strip() for x in v):
            raise ValueError(f"in the setup file {path}, {k} should be a list of topic names")
        setattr(s, k, list(dict.fromkeys(_topic(x.strip()) for x in v)))
    if ours := [t for t in s.topics if t in QUAILL_TOPICS or t.startswith("/quaill/")]:
        raise ValueError(f"the setup file {path} names {ours[0]}, which the recorder writes itself. It steers nothing, and reading it as commands would spoil the check")
    both = sorted(set(s.person) & set(s.software))
    if both:
        raise ValueError(f"the setup file {path} says that only a person and only software writes {both[0]}. If both do, leave it out of both lists")
    b = d.get("batch") or {}
    if not isinstance(b, dict) or any(k not in BATCH and not k.startswith("_") for k in b):
        raise ValueError(f"in the setup file {path}, batch may have {', '.join(BATCH)}")
    rate, sent = b.get("rate"), b.get("sent_commands")
    if rate is not None and (isinstance(rate, bool) or not isinstance(rate, (int, float)) or not 0 < rate < 100_000):
        raise ValueError(f"in the setup file {path}, batch.rate should be a number of readings a second")
    if sent is not None and not isinstance(sent, bool):
        raise ValueError(f"in the setup file {path}, batch.sent_commands should be true or false")
    s.batch = {k: v for k, v in (("rate", rate), ("sent_commands", sent)) if v is not None}
    return s


def starter(log) -> dict:
    """the questions, with the topics that this log has. The answers stay empty: a guess here would come back as somebody's word"""
    kinds: dict[str, str] = {}
    for m in log.messages:
        kinds.setdefault(m.topic, (m.schema_name or "").rsplit("/", 1)[-1])
    here = [t for t, k in kinds.items() if t not in QUAILL_TOPICS and (k in COMMAND_TYPES or k.lower() == "joy")]
    note = {} if here or candidates(log) else {"_no_commands_found": "No topic in this log has a command type that this program knows. If one of these steers the robot in a message type of your own, it belongs under own_commands: " + ", ".join(sorted(t for t in kinds if t not in QUAILL_TOPICS)[:40])}
    return {
        "robot": "",
        "_topics_in_this_log": {t: f"{kinds[t]}, {log.topic_counts[t]} messages" for t in sorted(here)},
        **note,
        **({"_perhaps_commands_of_your_own": c} if (c := candidates(log)) else {}),
        "_what_to_do": "Fill in the lists below with topics from above. Leave a list empty if you don't know. A topic that both a person and software write belongs in neither list.",
        **{x: y for k, v in TOPICS.items() for x, y in ((f"_{k}", v), (k, []))},
    }
