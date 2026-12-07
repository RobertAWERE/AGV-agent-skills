# AGV agent skills

Skills that let an AI agent (Claude, or any agent that supports the skills format) read data from automated
trucks and robots and explain it like a colleague would.

| Skill | What it does |
|---|---|
| [`agv-mcap-analysis`](skills/agv-mcap-analysis/SKILL.md) | Reads an `.mcap` recording and tells you, second by second, what the vehicle did and whether anything went wrong. **v2.0** |

---

## agv-mcap-analysis, explained simply

### What problem does it solve?

An automated truck records everything it does: how fast it drives, where it is, how high the forks are, what the
safety scanners see, every message the software writes. A few minutes of driving makes **hundreds of thousands** of
these little records. They are stored in an **MCAP** file, which works like a black-box flight recorder.

Reading that by hand takes hours. This skill does the reading for you and writes up the result like this:

> *13:07:08–13:07:23: entering the pallet.* The forks reach out in 5.5 s, the truck creeps the last 150 mm in at
> about 25 mm/s and stops exactly where the path planner told it to…

It also answers the questions a **tester** cares about:

- **Did it stop when it should?** For every stop it tells you how fast the truck was going, how long braking took,
  how far it rolled, what happened just before (E-stop button? safety field? error?), and whether the stop
  was *planned* by the software or *imposed* on it.
- **What went wrong?** Faults, warnings, dirty scanner windows, retries, Wi-Fi drops, all with times.
- **How sure can I be?** It says how precise each number is (for example "speed is measured every 10 ms, so stop
  times are ±10 ms") and lists anything wrong with the recording itself.

### How it works (4 steps)

```
 recording.mcap
      │
      ▼
 1. Inventory      what's inside? which format? (Ion export, ROS 1, ROS 2, protobuf, JSON…)
      │
      ▼
 2. Extract        read every message once, pull out drives, stops, forks, safety events, faults
      │
      ▼
 3. Digest         a fact sheet: tester summary, stop table, flags, timeline  (digest.md)
      │
      ▼
 4. Narrate        the agent turns the fact sheet into a plain-language story (chat or report file)
```

Steps 1–3 are Python scripts, so the facts are counted and measured, not guessed. Step 4 is the AI writing it up,
following strict rules: every claim needs a timestamp, and guesses are labelled as guesses.

### Quick start

```bash
# 1. install (once)
pip install -r skills/agv-mcap-analysis/requirements.txt

# 2. give the skill to your agent
cp -r skills/agv-mcap-analysis ~/.claude/skills/          # Claude Code
# (Claude apps: zip the skills/agv-mcap-analysis folder and upload it as a skill)

# 3. ask
"Here's a recording from this morning's test. What did the truck do? Save a report too."
```

You can also run the scripts yourself, without an agent:

```bash
cd skills/agv-mcap-analysis
python3 scripts/analyse.py my_recording.mcap --tz Europe/Brussels        # → mcap_analysis/my_recording/digest.md
python3 scripts/analyse.py test_day_folder/ --tz Europe/Brussels          # many files → mcap_analysis/index.md
python3 scripts/analyse.py my_recording.mcap --from 13:07:00 --to 13:08:00 # zoom in on one minute
python3 scripts/query.py mcap_analysis/my_recording around 13:07:23      # what happened at that moment?
python3 scripts/query.py mcap_analysis/my_recording stops                # every stop, with triggers
python3 scripts/query.py mcap_analysis/my_recording signal DriveBrake    # how one signal changed
```

### Good questions to ask the agent

- "What happened in this recording?"
- "Did the truck stop because of the E-stop? How long did it take and how far did it roll?"
- "Was the stop at 13:07:54 planned or forced?"
- "Here is test case TC_AP15001_03: expected SS1 stop within 40 ms of the E-stop. Pass or fail?"
- "Compare the stops across all recordings in this folder."
- "What was the brake output doing around 13:08:09?"

### What you get

| File | What it is |
|---|---|
| `digest.md` | The fact sheet: tester summary, stops, flags, data quality, timeline. Read this first. |
| `<name>_report.md` | The written report (when you ask for a file). |
| `events.log` / `safety.log` | The vehicle's own log and safety log, cleaned up, with times. |
| `changes.csv` | Every time any signal changed value. Open it in Excel. |
| `timeline.csv` | One row per second: speed, position, fork height, reach, safety field. |
| `index.md` | One row per recording when you analyse a folder. |

### Reading the stop table

| Column | Meaning |
|---|---|
| braking start | The last moment the truck was still at full speed. |
| standstill | The first moment the speed dropped to (almost) zero. |
| class | **planned**: the software meant to stop there. **safety stop**: an E-stop, safety alarm or error came first. **imposed**: the truck slowed while the software still asked for speed (something forced it). **unexplained**: none of these could be found. |
| trigger → standstill | Time from the first trigger (for example the E-stop button) until the truck stood still. |
| commanded vs actual | The speed the software asked for compared with the real speed, during braking. If the command stays high while the real speed drops, the stop was forced. |
| resolution | How often speed was measured. Every time in the table is ± this much. |

### Glossary

| Word | Meaning |
|---|---|
| **MCAP** | A file format for robot recordings: many "channels" of timestamped messages in one file. |
| **Topic / channel** | One stream of messages inside the recording, for example `/log` or `/odom`. |
| **AGV** | Automated guided vehicle: a truck that drives itself. |
| **Order / method** | A job the truck runs, like `PICK_001` (pick a pallet) or `DROP_001` (put it down), made of numbered steps. |
| **Reach** | On a reach truck, the forks slide forwards (out) and back (in). |
| **Protective field** | An area a safety scanner watches. If something enters it, the truck must slow down or stop. |
| **Muting** | Temporarily ignoring a field on purpose, for example when the truck drives into a rack and the rack would otherwise "trigger" the scanner. Normal, not a fault. |
| **E-stop** | Emergency stop button. |
| **SS0 / SS1 / SS2** | Standard stop types: SS0 = cut power now, SS1 = brake under control then cut power, SS2 = brake under control and hold. |
| **KAB-SAFE** | The safety controller on these trucks. Its log is the `/x90` topic. |
| **Digest** | The fact sheet the scripts produce for the agent. |
| **Profile** | A small settings file that tells the skill the signal names and conventions of a particular truck type. |
| **[verify]** | "We worked this out from the data, but it isn't documented. Check it on your truck." |

### Troubleshooting

| Problem | What to do |
|---|---|
| `No module named mcap` | Run `pip install -r skills/agv-mcap-analysis/requirements.txt` (add `--break-system-packages` if pip refuses). |
| "needs Python 3.9 or newer" | Install a newer Python. |
| "inventory only" | The recording uses a format with no decoder (flatbuffer, cbor…). Export it as ROS 2, protobuf or JSON. |
| "no readable messages… truncated" | The recording was not closed properly (power cut, full disk). Get a fresh copy if one exists. |
| "signals not found (profile names may not match)" | Your truck uses other signal names. Copy `profiles/ion-default.json`, fix the names (`query.py <folder> signals` lists them) and pass `--profile my_truck.json`. |
| Times are an hour off | Pass `--tz Europe/Brussels` (or your zone). The default is UTC. |
| A number looks wrong | Check the **Data quality** section of the digest first, then `query.py … around <time>`. |

### FAQ

**Does the AI make things up?** The numbers come from the scripts, not from the AI. The AI is told to give a timestamp for every claim, to mark
guesses, and to say when the data can't answer a question.

**Can it judge a 40 ms safety requirement?** Only if the data is precise enough. The digest states the resolution
(for example ±10 ms). If the resolution is too coarse for your limit, the verdict is INCONCLUSIVE, not PASS.

**Is my data uploaded anywhere?** The scripts run locally. Never commit recordings or reports to a repository:
`*.mcap`, `mcap_analysis/` and `*_report.md` are git-ignored here.

**It got something wrong. What now?** Open an issue with the digest (identifiers removed). Most fixes are a
profile change, not a code change.

### Test it

```bash
pip install foxglove-schemas-protobuf
python3 skills/agv-mcap-analysis/tests/test_smoke.py     # 45 checks; synthetic data only
```

More: [CHANGELOG](CHANGELOG.md) · [what went wrong in v1 and how v2 fixes it](docs/premortem-v1.md)
