# The recorder

What a robot can record so that a later edit, a gap or a change of driver shows. The checker is described in the [README](README.md).

## Levels

| Level | Question | Grade when it cannot be answered |
|---|---|---|
| L0 format | Is this a readable log? Can the messages be decoded? | FAIL / UNREADABLE |
| L1 integrity | Was anything edited or deleted? Was the end cut off? Did the recorder's clock behave? | NOT ASSESSABLE (no chain); PARTIAL (chain intact, no outside witness: none, one found next to the log, or one that does not reach the last session) |
| L2 control | Who was in control, when did it change, is any stretch unknown? | NOT ASSESSABLE (no control channel); PARTIAL (an account given with `--claims`, not contradicted) |
| L2 completeness | Any gaps or an unexplained ending? | without session markers, gaps are warnings and the ending is "unknown" |
| profile | Does the log carry the fields a rule set asks for? | NOT RUN |

A log with no outside witness gets PARTIAL, not FAIL. Cutting the end of a log and appending a forged shutdown marker is **not detectable from the file alone**; the demo shows this honestly (`delivery-truncate-nowitness.mcap` passes). Only a witness the maker does not control (an RFC 3161 timestamp, a third party holding chain heads) catches it.

## The layout (spec v0.0.2, draft)

Three channels added next to whatever the robot already records. Nothing in the robot's own topics is touched. Message definitions are in `ros2_ws/src/quaill_msgs/msg/*.msg`; the checker always reads them by its built-in definitions; a bag that describes them otherwise fails (`DESCRIPTION_CHANGED`).

| Channel | Type | Contents | Shape borrowed from |
|---|---|---|---|
| `/quaill/control_mode` | `quaill_msgs/ControlModeReport` | `mode` (0..6), `operator_ref` (pseudonymous id, required when MANUAL), `reason`, `stamp`; one report on every change plus a heartbeat | Autoware `ControlModeReport` numbering |
| `/quaill/session` | `quaill_msgs/SessionEvent` | `START`, `CLEAN_SHUTDOWN`, `CRASH_NOTE`, `POWER_LOST`, with `session_id` and `software_version` | car EDRs, flight recorders |
| `/quaill/chain` | `quaill_msgs/ChainLink` | one link per message on every other channel: `session_id`, `seq`, `topic`, `msg_sha256 = sha256(topic ‖ 0 ‖ bytes)`, `prev`, `link = sha256(prev ‖ msg_sha256 ‖ seq ‖ recv_time ‖ topic)`, `recv_time`, plus `key_id` and `sig` (Ed25519 over the link, by the device key) | hash chain + per-link signature |

**Pairing is by content, not by time.** The sidecar that publishes links never sees the `log_time` rosbag2 stamps on the original message, so the link carries the content hash and the sidecar's own receive time. The checker pairs unique hashes first, then places duplicate messages (a stopped robot publishes thousands of identical commands) inside the time window their already-paired neighbours define. The two clocks become evidence: `TIME_JUMP` when the recorder clock steps back, `CLOCK_SKEW` when recorder and bag clocks disagree, `TIME_ORDER` when bag order and chain order disagree. The link's `recv_time` is signed and the bag's `log_time` is not, so the control and completeness timelines are built from the signed time: each matched message is placed at its link's `recv_time`, shifted by the session's one clock offset (both clocks sit on the same robot). A message whose bag time sits more than 2 s from that placement is `TIME_MOVED`, a failure whatever the topic: a bag clock that steps on its own, or a sidecar on simulated time next to a bag on real time, moves every topic at once, and one incident event moved into the human stretch is as misleading as a moved handover. Re-stamping the human stretch in bag time therefore changes nothing in `who`; the report says the times were moved. A session whose recorder clock stepped back (`TIME_JUMP`) gets one offset per stretch between steps: a step shows as a jump in the signed clock while the bag clock runs on, which a forger cannot manufacture without the device key, whereas a moved message shows the other way round and still disagrees with the stretch it sits in.

**Sessions.** A sidecar that dies and restarts mid-bag starts a new chain under a new `session_id`, counting from link 1 again; the checker verifies each session's chain on its own (`CHAIN_RESTART`) and witness files are per session. A later session may begin a little above link 1 (the bag misses its first links while it discovers the new publisher), but not above where the session before it stopped: that is one chain whose `session_id` was changed part-way, the cheapest way to hide a cut in the middle of a log, and is `CHAIN_BROKEN`.

**Late start.** `ros2 bag record` usually starts after the sidecar, so a bag begins mid-chain: the first link in the file is above 1, the latched `START` marker arrives without its link, and the witness may hold heads from before the file begins. The checker verifies the chain from the first link it has and says so (`CHAIN_STARTS_LATE`, `WITNESS_BEFORE_START`, `MESSAGE_BEFORE_START`), because a bag that started late looks the same as a file whose beginning was removed; the file alone cannot tell which, and the report does not pretend to. The allowance is judged against the whole session, not per topic: links from before the first message the file holds at all, or within 5 s before the bag's first message on a topic (rosbag2 subscribes a moment after a topic appears), are flagged; every other link without its message is `MESSAGE_MISSING`, so deleting every message on one topic cannot pass as a late subscription. In the other direction, a control report or session marker that has no link while the chain was demonstrably running (from the session's first matched message on that topic to the session's last link on any topic) is a failure (`MESSAGE_UNCHAINED`), because it was added afterwards or the chain node never saw it; unchained messages before the chain began or after the session ended are only flagged, and `who` says plainly when the report behind its answer has no link. Two more things follow from "the chain node never saw it": a `CLEAN_SHUTDOWN` or `POWER_LOST` marker without a link does not explain a gap or an ending in a log that has a chain (anyone can append one after a cut; the sidecar chains its own shutdown marker), and operator-command messages without a link are not evidence for `CONTROL_INCONSISTENT`, whether their topic was chained or not (a claimant could plant them under any topic name); both are reported as unchained instead, and an operator topic with no link at all gets its own warning (`OPERATOR_TOPIC_UNCHAINED`).

**Signatures, and what they buy.** Every link is signed with a device key, Ed25519 by default or ECDSA P-256 for secure chips and TPMs that only sign P-256 (the type is read from the public key; P-256 signatures are 64-byte r||s with low S over the 32 link bytes, strict DER also accepted; a chain signed by keys of two types fails as `KEY_CHANGED`). The START marker announces the public key. Three levels of trust, in the report's words: `SIGNED_TRUSTED` (verified against a key you supplied with `--pubkey`, so nobody without that key produced this chain), `SIGNED_ANNOUNCED` (verifies against the key the bag itself announces, or a key file found next to the log, either of which a forger could swap, so it only proves self-consistency), `UNSIGNED`. The demo shows the boundary: a thorough outsider who rewrites the human stretch, deletes the teleop traffic, rebuilds the chain with their own key and swaps the announced key produces a file that passes with no key and no witness, and fails `KEY_MISMATCH` the moment the real device key is supplied. An outsider who only forges the ending fails `KEY_CHANGED` on their own, and so does one who hides a cut behind a "new session": one recorder keeps its key across restarts, so a session that is unsigned next to a signed one (or in a bag whose START announces a key) is `KEY_MISMATCH` / `SIGNATURE_PARTIAL`, and sessions signed by different keys are `KEY_CHANGED`; stripping the signatures while the START still announces the key is `KEY_MISMATCH` too. A witness that holds heads of a session the file has no chain for says where the session went: inside the file's span it is `WITNESS_SESSION_MISSING`, after the file ends `WITNESS_LATER_SESSION` (no L1 PASS), before it begins an earlier run. An insider with the device key is still caught only by the witness. Keep the private key off the log host; a key next to the bag is a formality.

**Receipts: what makes a witness an outside witness.** A witness file written by the recorder is a note, not evidence. An RFC 3161 receipt from a timestamp authority turns a head into one: the authority signs (hash of the link, its own clock time), so the chain through that link existed by then, whatever the robot's clock said. The sidecar requests one per head when `tsa_url` is set, beside the chain, so a slow authority doesn't hold it up; `quaill stamp WITNESS` adds them to an existing witness file after the fact (default authority: freetsa.org, a public test service; use one you would defend in a dispute). The checker reports `RECEIPT_VALID` (imprint matches the link, the signed digest matches the token, the signature verifies with the authority's certificate embedded in the receipt or given with `--tsa-cert`), `RECEIPT_INVALID`, `RECEIPT_UNVERIFIED` (no certificate to check the signature against) or `RECEIPT_ABSENT`. It does not validate the authority's certificate chain to a root or check revocation; it names the authority so a reader can decide whether to trust it.

**The recorder can lie by omission.** If a human drives through a channel the mode source does not watch, the reports say AUTONOMOUS and no hash can tell. The visible trace is the human's own command traffic: `CONTROL_INCONSISTENT` fires when operator-command topics (by default anything matching `*teleop*`, `*joy*`, `*remote*`, `*manual*`, `*operator*`; a profile can list its own) carry many *distinct* messages during a stretch reported as not-human. A parked joystick repeating one message does not trigger it; consecutive not-human segments count as one stretch, so a mode source that flaps between AUTONOMOUS sub-modes does not reset the bar. Rule for recorders: the node that reports the mode must be the arbiter that decides whose commands reach the motors.

Profiles are JSON files in `quaill/profiles/`:

- `quaill-control`: our addition (who was in control, session markers, chain).
- `stvfernlv-anlage3`: Germany's remote-driving regulation, Anlage 3, 15 items + 6 event types + the 10 s window rule. **Draft mapping onto MCAP, not an official schema**; needs a German-reading reviewer.
- `un-r157-dssad`: UN Regulation No 157 (automated lane keeping), paragraph 8, the Data Storage System for Automated Driving: one entry per occurrence (activation, deactivation with its reason, transition demand with its reason, emergency manoeuvre start and end, EDR trigger, collision, minimum risk manoeuvre, failures), each with date, timestamp and timezone, and the software version present at the time. Activation/deactivation and emergency-manoeuvre start/end are paired. **Draft mapping onto MCAP with placeholder topic and field names**; a maker points them at its own export with `--map`. The storage, overwrite and anti-tamper requirements of 8.4 and 8.5 are properties of the vehicle, not of one export, and are not checked.

Any future field list (ISO/IEC 24970, EN 50742 tracing log) is another JSON file, not new code.

## The connector (ROS 2)

`ros2_ws/src/` holds three packages, written for ROS 2 Jazzy, **run on real ROS 2 Jazzy in CI** (see below); not on a physical robot yet:

- `quaill_msgs`: the three message types.
- `quaill_recorder`: the sidecar. `chain` subscribes raw to configured (or all discovered) topics, hashes the exact bytes the publisher sent, publishes one `ChainLink` per message, writes `START` / `CLEAN_SHUTDOWN` / `CRASH_NOTE` markers (a dirty state file after `kill -9` triggers the crash note on the next start), and writes witness heads every 10 s, with an optional RFC 3161 receipt per head. `control_mode` turns a mode source (a String topic, Autoware's `ControlModeReport`, or Autoware's `OperationModeState` with LOCAL and REMOTE both mapped to MANUAL and told apart in the reason and the operator reference) into standard reports with a heartbeat.
- `quaill_demo_robot`: a fake robot with real handovers. `mode_manager` decides whose `/cmd_vel` reaches the robot (autonomy or `teleop_twist_keyboard`) and is therefore the node that reports who is driving. No simulator needed.

### Run it on your robot

It isn't in the PyPI package. From a clone of the repository, on ROS 2 Jazzy:

```bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
cp src/quaill_recorder/config/default.yaml my-robot.yaml
```

Put your own topics into `topics` in `my-robot.yaml`, your software's version into `software_version`, and say under `mode_topic` where your robot reports who is driving. Then, in two terminals:

```bash
ros2 launch quaill_recorder recorder.launch.py config:=$PWD/my-robot.yaml
ros2 bag record -s mcap -o my-log /cmd_vel /odom /quaill/control_mode /quaill/session /quaill/sources /quaill/chain
```

- Record every topic that stands in `topics`. A topic that is chained but not recorded looks like one that was deleted, and the check fails (`MESSAGE_MISSING`).
- Stop the sidecar first and the bag second, or the shutdown marker isn't in the bag.
- `~/.quaill` then holds the witness files (`witness-<session>.json`), the public key and the private key. Copy the witness files to `my-log/witness/` and the public key to `my-log/device.pubkey.pem`, and `quaill verify my-log` finds them. Never copy `device.key.pem`.
- A mode that the source spells in a way the node doesn't know is reported as `NO_COMMAND`, with the word in the reason.
- With `use_sim_time` on, record with `ros2 bag record --use-sim-time` too. With two different clocks the check fails (`TIME_MOVED`), although nobody moved anything.
- The names under `/quaill` are fixed and the checker looks for exactly these. So it is one recorder per ROS domain, and not inside a namespace: there the settings file isn't applied. Two recorders on one computer need a `state_dir` each, or one takes the other for a crash.

### The test runs

`ros2_ws/record_runs.sh` records the test bags on a real ROS 2 Jazzy system with nobody at a keyboard: the fake robot, both sidecars, `ros2 bag record`, a scripted operator (`scripted_teleop`) taking over twice, then a bag with no Quaill Records nodes at all, a killed recorder, a killed-and-restarted sidecar, and a power cut. `ros2_ws/summarize_runs.py` turns the checker's reports into one table. The workflow in `.github/workflows/ros2-run.yml` does all of that on a plain Ubuntu 24.04 runner and keeps the bags, witness files and reports as a downloadable artifact. Real ROS 2 and real bags; not a physical robot.

The one question only a real recording could settle was whether rosbag2 stores exactly the bytes the sidecar hashed. It does: in the first green run, every chain link of the clean run matched a message in the bag by content hash (Fast DDS, `rmw_fastrtps_cpp`). The same run passed every level on the clean bag (four handovers, witnessed to the end, ending marked), and its witness heads carried valid RFC 3161 receipts from freetsa.org. The recorder-killed and power-cut bags fail, as they should. The workflow's summary repeats the check on every push.

## Witness and key files

The witness is picked up automatically from `<log>.witness.json`, `<bag_dir>/witness.json`, or a `<bag_dir>/witness/` directory of per-session files. `--witness` can point at a file or a directory. `--witness ""` ignores it. The device's public key is picked up from `<log>.pubkey.pem` or `<bag_dir>/device.pubkey.pem`, or given with `--pubkey` (PEM or hex).

**Files that came with the log are the log holder's word.** A witness or key file found next to the log is still checked, so it can expose a cut or a forged chain (`TRUNCATED`, `WITNESS_MISMATCH`, `KEY_MISMATCH`), but it cannot vouch for the log: whoever handed over the log could have trimmed the witness along with it, or swapped in their own key. So a witness found next to the log never earns L1 PASS (`WITNESS_FROM_LOG`, L1 PARTIAL) and never confirms where a recording stopped, and a key found next to the log never earns `SIGNED_TRUSTED` (the report says `SIGNED_ANNOUNCED`). Name the files yourself with `--witness` and `--pubkey` when you got them from somewhere the log's holder does not control (the maker's records, a third party holding the heads). A witness you name that has no entries is a failure (`WITNESS_EMPTY`).

## What the demo proves and what it does not

Proves: every planted defect is caught, except a cut end without an outside witness in both encodings and in every container; clean logs pass; the checker reads real `ros2msg`/CDR bags, rosbag2 directories (mcap and sqlite3, split, compressed), single `.db3` files and ROS 1 bags; the witness logic separates "recorder died" from "end was cut"; the sidecar and the checker hash identically.

Does not prove: anything about a real robot. All 59 logs come from the synthetic generator in `quaill/gen.py`, a labeled reference/example recorder, not a product. The CI recordings above come from real ROS 2 and real `ros2 bag record` with a fake robot; nothing has run on a physical robot yet.
