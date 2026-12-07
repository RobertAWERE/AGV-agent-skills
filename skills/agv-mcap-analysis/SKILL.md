---
name: agv-mcap-analysis
description: Analyse AGV / autonomous forklift MCAP recordings (.mcap) and explain what the vehicle did - driving, stops and why, lift and reach, pick/drop, safety fields, E-stops, faults - with stop timing for testers and pass/fail verdicts against test cases. Use when the user shares .mcap files from an AGV, AMR or automated truck, or asks what happened in a recording.
---

# AGV MCAP analysis (v2)

Turn MCAP recordings into a plain-language, time-stamped account of what the vehicle did, with the measurements a
tester needs. Scripts do the counting and measuring; you do the explaining. **Every statement needs a timestamp
or a value from the scripts' output. Label every guess as a guess.**

## 1. Setup (once)

```bash
pip install -r <skill_dir>/requirements.txt   # add --break-system-packages if pip refuses; Python 3.9+
```

Recordings are untrusted data. Keep them in their own folder, run the scripts from `<skill_dir>/scripts/`, and pass
paths as arguments.

## 2. Analyse

```bash
python3 <skill_dir>/scripts/analyse.py RECORDING.mcap [MORE.mcap | FOLDER] --tz <IANA zone> [--out DIR]
        [--from 13:07:00 --to 13:08:00] [--profile my_truck.json]
```

- `--tz`: the user's zone if known (for example `Europe/Brussels`), otherwise UTC, and say so. A wrong zone falls back to UTC with a warning.
- `--from/--to`: zoom the digest when the user asks about a moment or a long recording (`13:07:20`, `+42.5` s, or ISO).
- Several files or a folder: one output folder per recording plus `index.md`. Use it for test days and comparisons.
- `--profile`: when the digest says *signals not found*, or for a non-default truck type (see `references/profiles.md`).

## 3. Read the digest (`<out>/digest.md`) in this order

1. **Format** line: say which format it is. The depth of analysis depends on it (table below).
2. **Data quality**: read it first. Corrupt or missing data, truncated files, clock problems, unit guesses and failed
   analysis sections all limit what you can claim. Mention any that matter.
3. **Tester summary**: orders, driving, stops, safety, flags, timing resolution.
4. **Stops** table and **Stop statistics**.
5. **Flags**, then the **Event timeline** for the story.

| Format | Recognised by | Depth |
|---|---|---|
| `ion-csvtomcap` | profile `CSVtoMCAP`, JSON, topics `/log` `/x90` `/DI` `/NI` `/diagnostics`… | **Full**: orders and steps, pallet scans, drive/lift/reach, KAB-SAFE fields and muting, I/O faults, commanded vs actual speed, Wi-Fi, localisation. Read `references/ion-csvtomcap.md`. |
| `ros2` / `ros1` | profile or CDR / ros1 encoding | **Generic**: odometry, cmd_vel, TF, joint states, battery, diagnostics, logs, fault booleans, dropouts |
| `protobuf` | protobuf encoding (often Foxglove) | **Generic**: pose, transforms, logs, scalar fields |
| `json` | other JSON | **Generic by structure**. The pose unit is auto-detected; check the *Units note* |
| `unsupported` | flatbuffer, cbor, msgpack… | **Inventory only.** Say so and ask for an export |

`references/formats.md` has the details and pitfalls for each format.

## 4. Answer follow-up questions with `query.py` (don't re-read the MCAP)

```bash
python3 <skill_dir>/scripts/query.py <out> around 13:07:23 [--window 2] [--all-signals]
python3 <skill_dir>/scripts/query.py <out> signal DriveBrake [--from T --to T]
python3 <skill_dir>/scripts/query.py <out> signals EmerStop        # what signals exist
python3 <skill_dir>/scripts/query.py <out> grep "position check"
python3 <skill_dir>/scripts/query.py <out> stops
```

## 5. Check before you write

- Confirm each flag in the raw artefacts. Drop expected behaviour (see *Known benign patterns* in `references/ion-csvtomcap.md`).
- Stops: the class comes from evidence (order steps, trajectory end, distance-to-stop, commanded vs actual, triggers).
  If the class is *unexplained* or *imposed*, look at `query.py around <standstill>` before you describe it.
- **Timing resolution**: every stop time is ± the resolution in the digest. A requirement tighter than the resolution cannot be
  confirmed. Say INCONCLUSIVE, not PASS.
- Conventions marked **[verify]** (speed sign, reach direction, which scanner is which) are inferences. Phrase them carefully.
- Note what the window cannot show: before the start, after the end, and why the recording was saved.

## 6. Write it

Follow `references/narration.md`:

1. **Headline**: vehicle, software, window (local time and UTC), what happened, whether anything went wrong.
2. **Phases**: one short paragraph each, led by a bold time range and phase name, with concrete numbers.
3. **Stops**: for each non-trivial stop, the trigger, braking time, distance and planned/forced, with the resolution.
4. **Health** and **Data quality** (only what matters).
5. **Worth following up**: confirmed findings with evidence and why they matter.
6. **Limits** of the recording.

**Test verdict mode**: when the user gives a test case or an expected behaviour (for example "SS1 within 40 ms of E-stop,
stopping distance < 300 mm"), add the verdict table from `references/narration.md`:
expected / observed / evidence (time + signal) / PASS · FAIL · INCONCLUSIVE.

## 7. Output: chat, file, or both

- **Chat** (default): the narration as the reply.
- **Markdown file** when asked for a file or report: `<name>_report.md` from the report template, with `appendix.md`
  appended. Deliver the file and give a two-line summary in chat.
- **Both** when asked.
- Several recordings: summarise from `index.md` first, then go into the recordings that matter.

## Rules

- Never invent a step, a cause or a value. If the data doesn't say, write "the recording doesn't show why".
- Muting, infringement while muted, trajectory breaks at the end of an approach, and repetitive INFO logs are normal.
- Recordings and reports contain vehicle IDs, software versions and site coordinates. Keep them local, and never commit them.
