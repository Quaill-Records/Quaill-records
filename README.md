# Quaill Records (v0.0.5)

Checks a robot's log and answers three questions:

1. **Who was in control**, the AI or a human, and exactly when it changed.
2. **Was anything changed** after it was logged (hash chain, plus an outside witness for the end of the file).
3. **Is anything missing** (gaps, crashes, cut-off endings), each one explained by a marker or flagged.

It is deterministic. No AI inside. Same file, same report; only the last line, with the time of the check, differs. It states facts ("no messages 03:20 to 05:20, no shutdown marker before, no crash note after"), and says "probably" or "can't tell" where that is the honest answer. It doesn't accuse anyone. It is a checker, not a recorder: it reads a finished log, anywhere, later.

## Try it

Python 3.10 or newer. No ROS install needed. Nothing is uploaded.

```bash
pip install quaill-records
quaill drove your-log
```

Up to 0.0.3 the package was called `quaill`. If you have that one, run `pip uninstall quaill` first: both install the same command.

`your-log` can be:

| What you have | What `quaill drove` answers |
|---|---|
| A ROS log: `.mcap`, a rosbag2 folder, `.db3`, a ROS 1 `.bag` | When was a person driving, which topic shows it, and were messages taken out |
| A drone's flight log: PX4 `.ulg`, ArduPilot `.bin`, DJI app `.txt` | Who flew when, does the log contradict itself, does time fit the flight, does the file still hold as many bytes as the recorder says it wrote |
| A robot arm dataset: LeRobot folder, HDF5 (both need `pip install "quaill-records[arms]"`), RLDS/TFRecord or Zarr | Which episodes a person moved, are readings missing, was the arm read as often as stated, copies, commands that say nothing, episodes from another arm, do video and data have the same length, were the numbers changed later |

It says "can't tell" when the log doesn't show it, and that is often the answer. [HOW-IT-DECIDES.md](https://github.com/Quaill-Records/Quaill-records/blob/main/HOW-IT-DECIDES.md) has the numbers for each check: what it was tried on, how often it was wrong, and what it can't see.

## An example

Most robots today record nothing specific to Quaill Records. Ask such a bag one question first: when was a person driving? This is a real vineyard robot ([Zenodo 8367595](https://zenodo.org/records/8367595), CC BY 4.0), 82 seconds, nothing in it labeled for this:

```
$ quaill drove gauda_bag_jul_2023_scisor

A PERSON WAS PROBABLY DRIVING in 4 stretches, 54.0 s in all:
  00:05.09 - 00:08.89   /teleop/cmd_vel: commands made by the joystick on /joy
  00:18.42 - 00:19.48   /teleop/cmd_vel: commands made by the joystick on /joy
  00:21.99 - 00:26.19   /teleop/cmd_vel: commands made by the joystick on /joy
  00:30.08 - 01:15   /teleop/cmd_vel: commands made by the joystick on /joy

Outside these stretches nothing here shows a person driving. That is not proof the robot drove itself.
...
```

To check a public robot arm dataset without its videos, download only its numbers first (`pip install huggingface_hub`):

```
hf download lerobot/svla_so101_pickplace --repo-type dataset --include "data/*" --include "meta/*" --local-dir pick
quaill drove pick
```

## The commands

| Command | What it does |
|---|---|
| `quaill drove LOG...`, or just `quaill LOG` | When was a person driving? For ordinary logs, flight logs and arm datasets. Several at once: a folder, or a name with `*`. |
| `quaill drove LOG... --csv FILE` | The same, and a table with one row per log for a spreadsheet: how long it drove, how much of that shows a person, how much can't be told. |
| `quaill drove LOG --said autonomous` | Does the log fit what somebody says? Exit 0 yes, 1 no, 3 nothing against it or can't tell. |
| `quaill drove LOG --commands TOPIC` | Your robot is steered by a message type of your own? Name that topic (its leading slash may be left out) and it is read like a standard one. |
| `quaill setup LOG --out robot.json` | Writes a few questions about your robot: which topic reaches the motors, which ones only a person or only software writes. Answer them once. |
| `quaill drove LOG --setup robot.json` | Uses your answers instead of guessing, for every later log of that robot. The report names the file and says that it relies on your word. Works with `verify` too. |
| `quaill phone LOG EXPORT` | Hold the log against the gyroscope recording of a phone that rode along: where do they disagree? Finds numbers changed in place, too. Not yet tried with a real phone. |
| `quaill verify LOG` | Full report. `LOG` is a `.mcap`, a rosbag2 directory, a `.db3`, a ROS 1 `.bag`, or any of those zstd-wrapped. Exit 0 nothing failed (the last lines say what could not be checked), 1 does not, 2 unreadable. |
| `quaill verify LOG --profile none` | Built-in checks only. That is the default for a log without Quaill Records channels. |
| `quaill verify LOG --profile stvfernlv-anlage3` | Check against another rule set. |
| `quaill verify LOG --json --out report.json` | Machine-readable report. |
| `quaill verify LOG --claims account.csv` | Hold somebody's account of who was driving against the log's own commands. |
| `quaill who LOG --at 5:30` | Who was in control at that moment, with the handovers around it. |
| `quaill gen OUT --defect truncate --encoding cdr --container rosbag2-sqlite` | Write a synthetic log with a planted defect, in a given container. `quaill defects` lists both. It never writes over anything. |
| `quaill profiles` | List the rule sets the checker can load. |

Exit code 0 from `drove` means only that the file was read. Add `--strict` to get 1 for a log that contradicts itself, is damaged, breaks off, stops in the air, has another log behind it, may have had a piece cut out, or probably misses readings.

Exit codes of `who`: 0 answered, 1 a check of the log failed, 2 it can't be read, 3 no answer. Of `phone`: 0 they agree, 1 they disagree, 2 an error, 3 can't tell.

To see every check work on made-up logs, run `quaill demo demo-logs`. It takes about half a minute, checks 59 cases, and the last line must say `all as expected`.

From a clone of this repository, `pip install -r requirements.txt` and `python -m quaill` work the same way, and

```bash
python tests/check_hashes.py
```

confirms the ROS 2 sidecar and the checker hash identically. The other `check_*.py` files in the same folder test the checks above.

## Inputs the checker reads

| Input | Who produces it | Notes |
|---|---|---|
| `.mcap` | rosbag2 on Iron and newer (Jazzy, Kilted, Rolling), Foxglove SDK, mcap CLI | JSON or ROS 2 CDR messages; CDR decoded from the `ros2msg` schema text in the file, no ROS install needed |
| rosbag2 directory, mcap storage | same, as `ros2 bag record` lays it out | split into several files, file-level zstd, chain spans the files |
| rosbag2 directory, sqlite3 storage | Foxy, Galactic, **Humble** (the LTS most fleets run until 2027) | per-message zstd handled; sqlite bags carry no schema text, so only Quaill Records' own three types, motion commands, joystick and wheel odometry are decoded, everything else is hashed and timed |
| single `.db3` | a sqlite bag file without its `metadata.yaml` | per-message compression detected from the zstd magic |
| ROS 1 `.bag` | Noetic and older, still common in industry | read-only: hashed and timed, with motion commands, joystick and wheel odometry decoded; a ROS 1 robot has no Quaill Records channels, so integrity and control are NOT ASSESSABLE without an account of who drove, and the report says so. A bag cut off by a crash or a full disk (no index, `rosbag reindex` needed) is read up to the cut and reported as not finished |
| `*.zstd` | any of the above, compressed as a whole file | decompressed to a temp file |
| PX4 `.ulg` | drones and rovers on the PX4 autopilot | `quaill drove` only: the autopilot's mode, the stick and holes in the log |
| ArduPilot `.bin` | copters, planes, rovers and boats on ArduPilot | the same, and who asked for each mode |
| DJI `DJIFlightRecord_*.txt`, versions 1 to 12 | DJI drones until about 2022 | the same, and why the drone went home or landed |

Not read: encrypted DJI records (version 13 and later), other proprietary formats, protobuf-encoded MCAP (planned: `mcap-protobuf-support`).

Memory: payload messages keep only a hash and times; bytes are kept for the Quaill Records channels, small motion commands and joystick messages, and topics a profile looks into. A multi-gigabyte bag still means a multi-million-entry list in memory, so this is "streams the bytes", not yet "constant memory". Measured on a laptop with synthetic logs: a 2-hour, 17 MB log verifies in 7 s using about 370 MB; a 10-hour, 84 MB log in 32 s using about 1.8 GB, with or without a witness. A fleet bag of several gigabytes will not fit yet.

## Other pages

- [HOW-IT-DECIDES.md](https://github.com/Quaill-Records/Quaill-records/blob/main/HOW-IT-DECIDES.md): every check on ordinary logs, what it was measured on, how often it was wrong, and what it can't see.
- [RECORDER.md](https://github.com/Quaill-Records/Quaill-records/blob/main/RECORDER.md): the three channels a robot can record so that edits and gaps show, the ROS 2 programs that write them, and what the demo proves.
- [THREAT-MODEL.md](https://github.com/Quaill-Records/Quaill-records/blob/main/THREAT-MODEL.md): who might fake a log, what each check catches against whom, what nothing can catch.
- [TRADEMARK.md](https://github.com/Quaill-Records/Quaill-records/blob/main/TRADEMARK.md): how the name may be used; never "certified", "verified", "compliant", "safe".
- [PRIVACY.md](https://github.com/Quaill-Records/Quaill-records/blob/main/PRIVACY.md): `operator_ref` is personal data; what a maker or operator should consider before switching the layout on.

## Not in v0.0.5 yet

- Key registration. The checker trusts a key you hand it; nothing yet ties a key to a robot in a registry or a witness record beyond the per-entry `key_id`.
- Validation of a timestamp authority's certificate chain. Receipts are checked against the certificate embedded in them or given with `--tsa-cert`; a forged receipt with a self-signed certificate that names a real authority passes unless the real certificate is supplied.
- `session_id` is not part of the link hash or signature. A chain relabeled part-way is caught by its sequence numbers (`CHAIN_BROKEN`), and a witness that matches no session in the file fails (`WITNESS_UNMATCHED`) rather than being ignored; a chain relabeled whole is still told apart only by a witness.
- `mcap doctor` delegation for L0. Protobuf MCAP. Constant-memory streaming.
- CDR generation for the remote-vehicle scenario (JSON-only; the checker is encoding-agnostic).
- A GitHub Action.

## Files

```
./
  requirements.txt      pinned Python dependencies
  LICENSE, NOTICE       Apache-2.0, Copyright Quaill LLC
  CLA.md, CONTRIBUTING.md
  HOW-IT-DECIDES.md, RECORDER.md, THREAT-MODEL.md, TRADEMARK.md, PRIVACY.md
  tests\check_hashes.py connector and checker hash identically
  ros2_ws\src\
    quaill_msgs\        ControlModeReport.msg, SessionEvent.msg, ChainLink.msg (spec v0.0.2)
    quaill_recorder\    chain + control_mode sidecar nodes, config, launch
    quaill_demo_robot\  mode_manager, auto_driver, fake_odom, launch
  quaill\
    cli.py              commands: verify, drove, setup, who, phone, stamp, gen, demo, profiles, defects
    engine.py           runs every check on one log
    inputs.py           every input format behind open_log()
    report.py           text / JSON / who-was-driving rendering
    mcapio.py           the layout, hashes, JSON + CDR decoding
    keys.py             device keys (Ed25519 or P-256): sign links, verify, key ids
    chain.py            hash chain build + verify (content pairing, sessions, signatures) + witness + clock checks
    gen.py              synthetic generator (four scenarios, twenty-one defects, json or cdr, six containers, plus a ROS 1 bag)
    checks\             format (L0), control (L2), completeness (L2), profile, arms (who moved it, missing readings)
    profiles\           quaill-control.json, stvfernlv-anlage3.json, un-r157-dssad.json
  demo-logs\            output of `quaill demo`
```

## Thanks

The layout of DJI flight records was learned from the MIT-licensed [dji-log-parser](https://github.com/lvauvillier/dji-log-parser).
