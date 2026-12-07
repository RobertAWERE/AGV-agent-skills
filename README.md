# AGV agent skills

Agent skills for analysing data from automated guided vehicles (AGVs), autonomous forklifts and AMRs.
Each skill is a folder with a `SKILL.md` (instructions for the agent), scripts and references, and works with Claude
and other agents that support the skills format.

## Skills

| Skill | What it does |
|---|---|
| [`agv-mcap-analysis`](skills/agv-mcap-analysis/SKILL.md) | Reads an `.mcap` recording, detects its format, extracts the facts and narrates second by second what the vehicle did: order steps, driving, lift and reach, pick/drop, safety fields and muting, faults and health. Output in chat, as a Markdown report, or both. |

### agv-mcap-analysis: supported formats

| Format | Depth |
|---|---|
| Ion Core `CSVtoMCAP` export (KAB-PC / KAB-SAFE) | Full: methods and steps, pallet scans, mast/reach/drive, KAB-SAFE fields and muting, I/O faults, Wi-Fi, localisation |
| ROS 2, ROS 1 | Generic: odometry, TF, joint states, battery, diagnostics, logs, fault booleans, topic dropouts |
| Protobuf (Foxglove schemas) | Generic: pose, frame transforms, logs, scalar fields |
| Generic JSON | Generic, recognised by structure |
| Flatbuffer, CBOR, msgpack, other | Inventory only |

## Install

```bash
# Claude Code: personal skills folder
cp -r skills/agv-mcap-analysis ~/.claude/skills/
pip install -r skills/agv-mcap-analysis/requirements.txt
```

For Claude apps that accept skill uploads, zip the `skills/agv-mcap-analysis` folder and upload it.

## Use

Give the agent an `.mcap` file and ask what happened, for example *"What did the truck do in this recording? Save a report too."*
The agent runs:

```bash
python3 scripts/analyse.py RECORDING.mcap --out mcap_analysis/<name> --tz Europe/Brussels
```

It then reads `digest.md` and writes the narration. The scripts also run standalone.

## Test

```bash
pip install foxglove-schemas-protobuf
python3 skills/agv-mcap-analysis/tests/test_smoke.py
```

The test builds synthetic ROS 1, ROS 2, protobuf, JSON and flatbuffer recordings and checks that the planted events are found.

## Data handling

Recordings and reports contain vehicle IDs, software versions and site coordinates. Keep them out of this repository:
`*.mcap` and `mcap_analysis/` are git-ignored.
