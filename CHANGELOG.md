# Changelog

## agv-mcap-analysis 2.0.0

Built from a [premortem of v1](docs/premortem-v1.md): every failure found there is fixed and covered by a test.

**New for testers**
- **Stop analysis** on raw speed samples (10 ms on Ion exports): braking start, standstill, braking time, stopping distance,
  mean and peak deceleration, first trigger, trigger→braking and trigger→standstill times, and the **timing resolution**.
- **Stop classification**: planned / safety stop / safety stop (protective field) / imposed (commanded speed still high) / unexplained,
  using order steps, trajectory end, distance-to-stop and **commanded vs actual speed**.
- **Stop statistics** (min / median / max per class) for repeatability across runs.
- **Tester summary** at the top of every digest.
- **`query.py`**: `around <time>`, `signal <name>`, `signals`, `grep`, `stops`.
- **Zoom**: `--from/--to` (wall clock, `+seconds` or ISO).
- **Batch**: pass several files or a folder and get an `index.md` with one row per recording.
- **Test-verdict template** (expected / observed / evidence / PASS-FAIL-INCONCLUSIVE).
- **Vehicle profiles** (`profiles/*.json`): signal names, conventions, thresholds and safety triggers, overridable with `--profile`.

**Robustness**
- Constant memory: messages are streamed, and only the signals that are analysed are kept, in compact arrays
  (1 h Ion recording: 75 MB, 7.5 s; 1 h JSON: 185 MB, was 490 MB).
- Every analysis section is isolated, so one bad value can no longer kill the whole report.
- Decode failures, corrupt messages, truncated files, identical or unset timestamps and unknown time zones are reported under **Data quality**.
- JSON pose units are auto-detected (m vs mm). Localisation jumps no longer look like driving.
- Repeated important log lines (order steps, axis moves, errors) are never dropped on long recordings.
- Orders cut off by the recording window are marked *running at start* / *still running at end*.
- Repeated flags are grouped (×N with first and last occurrence).

**Docs**
- ELI15 README with glossary, troubleshooting and FAQ.

## agv-mcap-analysis 1.0.0
- First version: format detection, Ion and generic extractors, facts digest, narration template.
