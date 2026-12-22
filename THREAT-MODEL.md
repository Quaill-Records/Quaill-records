# Threat model (spec v0.0.2)

One page on who might fake a robot log, what each check catches against them, and what nothing in this design can catch. Read it before trusting any PASS.

## What is being protected

| Asset | Where it lives | Who controls it |
|---|---|---|
| The log (the bag) | the robot, then wherever the maker or operator copies it | maker or operator |
| The chain (`/quaill/chain`) | inside the bag | the sidecar on the robot, so: maker or operator |
| Witness heads | the sidecar's state directory, then a third party | should be a party the maker does not control; today it is the robot itself unless `tsa_url` is set |
| Control reports (`/quaill/control_mode`) | inside the bag | whoever wrote the mode source: maker |
| Device key | the robot; the checker only needs the public key | maker; should live in a TPM or secure element, never next to the log |

## Adversaries and what they can do

| Adversary | Motive | Capabilities |
|---|---|---|
| **Maker** | the robot gets blamed; make it look like the human or the environment | holds the file, the recorder, the clock, the mode source, and (today) the witness file |
| **Operator / deployer** | the operator gets blamed; make it look like the robot | holds the file after the fact; usually not the recorder |
| **Outside attacker** | discredit evidence, or extort | gets a copy of the file; maybe the witness heads |
| **Witness insider** | collude with the maker | can back-date or drop heads |

## What each check catches, against whom

| Attack | Catchable? | By what | Against whom |
|---|---|---|---|
| Edit a message after recording | Yes | chain: link hash ≠ message hash (`MESSAGE_EDITED`) | anyone who holds only the file |
| Delete a message and its link | Yes | chain: sequence gap, prev mismatch (`CHAIN_BROKEN`) | anyone who holds only the file |
| Delete and rebuild the whole chain | **Only with a witness** | witness head ≠ file head (`WITNESS_MISMATCH`) | anyone, including the maker, if the witness is outside |
| Cut the end and append a forged shutdown | **Only with a witness** if the forger holds the device key and chains the marker | witness holds a later head (`TRUNCATED`) | same |
| Cut the end and hand over an empty witness file, or the recorder's own witness trimmed to the cut, next to the log | Yes, as "not confirmed" | a witness found next to the log is the log holder's word: it is checked, but it never earns L1 PASS (`WITNESS_FROM_LOG`, L1 PARTIAL) and never confirms where a recording stopped (a missing shutdown marker stays `ENDING_UNEXPLAINED`); a witness named with `--witness` that has no entries is `WITNESS_EMPTY`, a failure | anyone who holds the file and the recorder's witness file |
| Rebuild the chain with your own key and put your key file next to the log | Yes, as "not confirmed" | a key file found next to the log is the log holder's word: matching it is `SIGNED_ANNOUNCED`, never `SIGNED_TRUSTED`; only a key named with `--pubkey` earns `SIGNED_TRUSTED` | anyone without the device key |
| Cut the end and append an unchained shutdown marker (no key needed) | Yes | a shutdown marker the chain never saw does not count: `ENDING_UNEXPLAINED` (`MESSAGE_UNCHAINED` names it); the same holds for a shutdown marker planted before a gap | anyone who holds only the file |
| Remove a stretch from the middle and relabel every later link as a new session, so each half checks on its own | Yes | a later session may not begin above the link where the session before it stopped (a restarted recorder counts from 1 again, and `seq` is inside the link hash); one that does is `CHAIN_BROKEN`, with or without a witness; the witness adds `TRUNCATED` | anyone who holds only the file |
| Cut the end, or a stretch from the middle, and rebuild what follows as a **new chain session** that is unsigned, or signed with your own key and announced in a planted START (no device key needed) | Yes | one recorder keeps its key across restarts: an unsigned session in a bag whose START announces a key, or next to a signed session, is `KEY_MISMATCH` / `SIGNATURE_PARTIAL`; sessions signed by different keys are `KEY_CHANGED` (the key lookup follows the chain, so a START chained in a session announces that session's key) | anyone without the device key |
| Strip every signature from the links, leave the START announcing the key | Yes | `KEY_MISMATCH`: a recorder that announces a key signs every link (editing the START too means rebuilding the chain: see the unsigned-rebuild row) | anyone who holds only the file |
| Remove a whole recorder session: the last one, cut at one of its witnessed heads, or only its links | Yes with a witness | heads of a witnessed session the file has no chain for are placed on the bag's clock: inside the file's span, `WITNESS_SESSION_MISSING` (fail); after the file ends, `WITNESS_LATER_SESSION` (the witness does not confirm the end, so no L1 PASS, and an unmarked ending stays `ENDING_UNEXPLAINED`); before the file begins, `WITNESS_OTHER_SESSION` (an earlier run) | anyone who holds the file |
| Remove the beginning of the file | **Flagged, not decided** | a bag that started after the sidecar looks the same (`CHAIN_STARTS_LATE`, `MESSAGE_BEFORE_START`); a witness head from before the file's first link only confirms the chain existed earlier, not what it held | anyone who holds only the file |
| Remove the first messages on one topic, or every message on it | Yes, beyond 5 s | links from inside the stretch the file covers are `MESSAGE_MISSING`; only links within 5 s before the bag's first message on that topic are allowed as a late subscription (`MESSAGE_BEFORE_START`) | anyone who holds only the file |
| Insert a control report or session marker (no link) | Yes while the chain was running; **flagged** outside it | `MESSAGE_UNCHAINED` is a failure between the chain's first and last matched message, a warning before or after; `who` still answers from the file as written, so read the report first | anyone who holds only the file |
| Strip the chain channel from the file, keep the witness | Yes with a witness | `WITNESS_WITHOUT_CHAIN`: a witness is a claim that a chain existed | anyone who holds only the file |
| Relabel the chain's `session_id` so the witness matches nothing | Yes with a witness, as a failure to confirm | `WITNESS_UNMATCHED`; the session id is not inside the link hash or signature, so the checker cannot say which file the witness belongs to (spec change planned) | anyone who holds the file and the witness |
| Rebuild the chain without signing it | Yes if the real public key is supplied | `KEY_MISMATCH`: a chain with no signatures was not produced by that key | anyone without the device key |
| Stop recording for a while | Yes, as a gap | `GAP_UNEXPLAINED` unless a marker explains it | recorder operator |
| Kill the recorder | Told apart from a cut **only with a witness** | `ENDING_UNMARKED` vs `ENDING_UNEXPLAINED` | same |
| Set the clock back | Partly | `TIME_JUMP`, `CLOCK_SKEW`; witness gives an outer bound | maker |
| Re-stamp messages in bag time (move the human stretch to the moment of the incident, or the incident into the human stretch; bytes and links untouched) | Yes, beyond 2 s | the link's `recv_time` is signed and the timelines are built from it; any moved message is a `TIME_MOVED` failure, so `who` answers from the signed times and a moved incident is named. A session whose recorder clock stepped (`TIME_JUMP`) gets one offset per stretch between steps, so the same holds there; the one shape it misses is a block moved into a recording gap of such a session | anyone who holds the file |
| Plant operator-command messages (no links) during an autonomous stretch, to "prove" a hidden human, on a chained topic or on a topic name of your own | Yes | with a chain in the log, messages without a link are not evidence whatever their topic: no `CONTROL_INCONSISTENT`; they are reported as `MESSAGE_UNCHAINED`, and an operator topic with no link at all as `OPERATOR_TOPIC_UNCHAINED` | claimant or operator who holds only the file |
| Fill a hole in the control reports (the mode source stopped after a takeover) with unchained reports | Yes | a session's coverage of a topic runs to the session's last link, not to its last chained report on that topic: `MESSAGE_UNCHAINED` fail | anyone who holds only the file |
| Plant a control report where no chain covers the time (before START, during a sidecar outage) | **Flagged, not decided** | `MESSAGE_UNCHAINED` warning; `who` answers from it but says the report has no chain link | anyone who holds only the file |
| Report AUTONOMOUS while a human drives through an unwatched channel | **Partly** | `CONTROL_INCONSISTENT` if the human's commands are on a chained topic: one with a usual name (`*teleop*`, `*joy*`, ...), or, whatever its name, the topic the motor commands repeated while a human was reported in control and repeated again when none was (commands that were smoothed, limited or scaled on the way are followed by their shape, which is weaker evidence and so a warning, `CONTROL_SUSPECT`; the same warning is given when more than half of the time called autonomous followed the human's topic, because an unusual honest wiring can look the same; commands mixed with others, a topic that carries the autonomy's commands too, and a log that never reports a human are not covered, and the report says so where it can tell: `COMMAND_SOURCE_SHARED`, `OPERATOR_INPUT_UNTRACED`); consecutive not-human segments count as one stretch, so flapping between AUTONOMOUS sub-modes does not reset the distinct-messages bar; otherwise invisible | maker |
| Drive through a channel that is not recorded at all | **Partly** | if the commands that reached the motors are missing too, wheel odometry in the log shows movement no command explains (`MOTION_UNEXPLAINED`, a warning: a push or a slope looks the same); if the motor commands are recorded but not where they came from, nothing here can tell | maker |
| Hand over a log without control reports and a false account of who drove | **Partly** | `--claims`: the account is contradicted when the motors followed the human's topic in a stretch it calls autonomous (`CONTROL_INCONSISTENT`); an account that never admits a human leaves nothing to learn from unless the topic has a usual name or the wheels followed a recorded joystick for 10 s (`CONTROL_SUSPECT`, a warning: software can publish joystick messages too; a stick that matches better shifted later is taken as somebody copying the robot and not reported; one moved slightly AHEAD of the robot still is, and then the report says the commands' timing does not show the stick made them; command changes that land within 2 ms after the stick's off-beat messages are reported even in short turns, at odds below one in a billion; they must also move the way the stick moved, pooled over all such stretches; a teleop node that sends on its own timer leaves no such timing; measured false hits on honest robots: 0 in common setups, 3-7 in 100 five-minute logs for a node that re-sends an unrecorded command on every joystick message or a joystick and a sensor read by one thread); otherwise `COMMAND_SOURCES` lists what steered | maker, operator |
| Record honestly but lie in the recorder itself (fake sensor values) | **No** | nothing in a checker can; this is what signing keys and independent sensors are for | maker |
| Back-date witness entries | Yes for heads that carry an RFC 3161 receipt; otherwise **no** | the receipt's signed time comes from the timestamp authority's clock (`RECEIPT_VALID`); a head without one is the recorder's word (`RECEIPT_ABSENT`). The authority's certificate chain is not validated, so a forged receipt with a self-signed certificate that names a real authority passes unless the real certificate is given with `--tsa-cert`; the report names the authority. sha1 imprints are refused | witness insider, maker |
| Extend or rebuild the chain without the device key | Yes if the real public key is supplied or a witness exists, else **no** | signatures: the forger must sign with a different key (`KEY_MISMATCH` against the supplied key, `KEY_CHANGED` when the key switches mid-file) | anyone without the device key |

## Rules this implies for recorders

1. The node that publishes the control mode must be the one that decides whose commands reach the actuators. A flag next to the arbiter can lie; the arbiter cannot.
2. Chain every topic a human could command through, not just the actuator topic. Otherwise `CONTROL_INCONSISTENT` has nothing to see.
3. Witness heads must leave the robot while it runs, to a party the maker does not control. A witness file on the robot is a convenience, not evidence.
4. Sign links with a device key that is not stored next to the log.
5. Write the shutdown marker from a path that survives power loss if you can (capacitor, UPS); the checker rewards the marker but cannot require hardware.
6. Chain your own shutdown marker. A `CLEAN_SHUTDOWN` without a link is worth nothing to the checker, because anyone can append one after a cut; `quaill_recorder` waits for its own subscription to hand the marker back and chains it before it exits.

## What the checker promises, in one sentence each

- PASS on L1 with a witness: nothing in this file was changed, removed or cut since the witnessed heads were taken.
- PASS on L1 without a witness: nothing in the middle was changed or removed; the end is unverified.
- PASS on L2 control: the control reports are present, continuous, name an operator whenever a human drove, and do not contradict the recorded command traffic.
- PASS on L2 completeness: every silence longer than the threshold has a marker that explains it, and the log ends with a marker or a witnessed head; where the log has a chain, a shutdown marker counts only if the chain saw it.
- Nothing here says the recorder told the truth when it wrote. That trust comes from outside the file: keys, witnesses, and pulling the log yourself.
