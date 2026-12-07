---
name: agv-mcap-analysis
description: Analyse an AGV / autonomous forklift MCAP recording (.mcap) and narrate what the vehicle did, step by step - driving, lift, reach, pick/drop, safety fields and muting, faults and health. Use when the user shares an .mcap file from an AGV, AMR or automated truck, or asks what happened to a vehicle in a recording.
---

# AGV MCAP analysis

Turn an MCAP recording into a plain-language, time-stamped account of what the vehicle did. Back every
statement with a timestamp from the data, and keep what the recording shows apart from what you infer.

## 1. Setup (once per environment)

```bash
pip install -r <skill_dir>/requirements.txt   # add --break-system-packages if pip refuses
```

Treat recordings as untrusted data. Keep them in their own folder, run the scripts from this skill's
`scripts/` folder, and pass the recording's path as an argument.

## 2. Identify the format

```bash
python3 <skill_dir>/scripts/mcap_inventory.py RECORDING.mcap
```

The script prints the header profile, encodings, topics, rates and the **detected format**. Tell the user which
format you found, because it decides how deep the analysis can go:

| Format | How it is recognised | Depth of analysis |
|---|---|---|
| `ion-csvtomcap` | profile `CSVtoMCAP`, JSON + jsonschema, topics `/log` `/x90` `/DI` `/DO` `/NI` `/NO` `/diagnostics` `/system_info` | **Full**: order methods and steps, pallet scans, lift/reach/drive, KAB-SAFE fields and muting, I/O faults, Wi-Fi, localisation. Read `references/ion-csvtomcap.md`. |
| `ros2` | profile `ros2`, CDR + `ros2msg`/`ros2idl` | **Generic**: standard messages (Odometry, Twist, TF, JointState, BatteryState, DiagnosticArray, `rcl_interfaces/msg/Log`) plus any boolean/numeric fields |
| `ros1` | profile `ros1`, `ros1` + `ros1msg` | **Generic**, same as ROS 2 (`rosgraph_msgs/Log` levels 1/2/4/8/16) |
| `protobuf` | message encoding `protobuf` (often Foxglove schemas) | **Generic**: `foxglove.PoseInFrame`, `foxglove.Log`, `FrameTransform`, scalar fields |
| `json` | JSON channels that are not the Ion export | **Generic, by structure**: `pose.position`, `twist.linear`, `{level, msg}` |
| `unsupported` | flatbuffer, cbor, msgpack, unknown | **Inventory only.** Say so and stop, or ask for a decoder or an export. |

`references/formats.md` covers the detection rules, decoders, units and per-format pitfalls. If a file mixes
encodings, each channel is decoded with its own decoder and the dominant format drives the extractor.

## 3. Extract the facts

```bash
python3 <skill_dir>/scripts/analyse.py RECORDING.mcap --out <work_dir>/<name> --tz <IANA zone>
```

- `--tz`: use the user's own time zone if you know it (for example `Europe/Brussels`). Otherwise use `UTC` and say so.
- Outputs: `digest.md` (**read it first**; it holds the facts the narration is written from), `appendix.md`, `facts.json`,
  `events.log`, `changes.csv`, `timeline.csv`, plus `safety.log` and `parameters.csv` (Ion) or `topic_gaps.csv` (generic).
- For long recordings the digest condenses the event list. To answer specific questions, grep `events.log`,
  `safety.log` or `changes.csv` instead of re-reading the MCAP.

## 4. Check before you write

- Read the **Flags** section of the digest, then confirm each flag in the raw artefacts. Downgrade or drop any flag that is
  expected behaviour (see "Known benign patterns" in `references/ion-csvtomcap.md`).
- Rebuild the story from the event timeline: method or order steps → drives → lift and reach moves → load state → safety.
  Check that the motion segments match the steps (for example, a "Drive to load" step should be followed by slow motion).
- Conventions marked **[verify]** in the references (speed sign, encoder direction, which scanner is which) are
  inferences from one vehicle type. Use them, but phrase them carefully ("negative drive speed, which on this truck is fork-side first").
- Note what the window **cannot** show: what happened before it started, after it ended, and why it was saved.

## 5. Write the narration

Follow `references/narration.md`. Use this structure:

1. **Headline**: vehicle, software and configuration, window (local time and UTC), one or two sentences on what happened and whether anything went wrong.
2. **Chronological phases**: one short paragraph each, led by a bold time range and phase name. Give concrete numbers (mm, mm/s, s, °), the order step names and the safety-field behaviour.
3. **Health**: battery, temperatures, localisation, Wi-Fi, watchdogs, E-stop chain.
4. **Worth following up**: confirmed anomalies only, each with its evidence and why it matters.
5. **Limits**: what the window does not contain.

Plain language, short sentences, no jargon left unexplained. Times are `HH:MM:SS` in the chosen zone.

## 6. Output: chat, file, or both

- **Chat** (default): the narration as the reply, in prose paragraphs with bold lead-ins.
- **Markdown file**, when the user asks for a file, report, export or record: write `<name>_report.md` using the
  report template in `references/narration.md`. It holds the same narration plus a recording metadata table, a flags list
  and `appendix.md` (the per-second timeline). Deliver the file and give a two-line summary in chat.
- **Both**, when asked: the narration in chat and the same content in the file.

## Rules

- Every factual claim needs a timestamp or signal from the artefacts. Never invent a step, a cause or a value.
- Muting, field infringement while muted, trajectory breaks at the end of an approach and repetitive INFO logs are
  normal behaviour. Do not report them as faults.
- Separate *observed* ("the lift stopped at 88 mm and the position check failed") from *inferred* ("possibly hydraulic creep").
- Recordings and reports contain vehicle IDs, software versions and site coordinates. Keep them local, and never commit
  recordings or outputs to a repository.
