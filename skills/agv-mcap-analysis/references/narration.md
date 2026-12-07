# Writing the narration

## Style
- Plain language a test engineer or site lead can read once and act on. Explain each term the first time it appears
  ("the pallet-pocket scanner, which measures the pallet front").
- Short paragraphs, each led by a **bold time range and phase name**. Prose, not bullet dumps.
- Concrete numbers with units: mm, mm/s, s, °, %, dBm. Round sensibly (843 mm → "about 850 mm").
- Times are `HH:MM:SS` in the chosen zone. Give UTC once in the headline if the zone is not UTC.
- Observed vs inferred: state what the data shows, then mark any interpretation ("probably", "consistent with", "[verify]").
- Don't name causes the data cannot support. Don't call normal behaviour a fault (see the benign list in `ion-csvtomcap.md`).
- Close with what the window cannot show.
- Stops: name the class in words ("a planned stop at the end of the approach", "a safety stop: the E-stop was pressed at
  10:00:10.000 and the truck stood still 360 ms later, after 140 mm"). Always give the timing resolution with stop timings
  ("±10 ms"). For *imposed* stops, say the software was still asking for speed while the truck slowed.
- Data quality: if the digest lists problems (corrupt messages, truncation, clock or unit guesses, failed sections),
  mention the ones that affect the story, and say what can't be concluded because of them.

## Chat template

```
<Headline paragraph: the window (local time + UTC), vehicle ID, software/application/config versions, safety firmware.
One or two sentences on what happened, and whether anything stopped or faulted.>

**HH:MM:SS–HH:MM:SS: <phase name>.** <what the vehicle did: order and step, motion with distance/speed/direction,
lift/reach with from→to, scan results, safety-field switching and muting, in time order>

... one paragraph per phase (typical phases: preparing, approach, entering/lift, leaving, return/drop, put-down,
waiting/leaving; for generic formats: idle, drive legs, stops, lift moves, faults) ...

**Stops.** <only if there are safety, imposed or unexplained stops, or the user asked: per stop the trigger, braking time,
distance, deceleration, planned or forced, ± resolution>

**Health during the window.** <battery, temperatures, localisation quality and corrections, Wi-Fi, watchdogs, E-stop chain>

**Worth following up:**
- **<Short name>.** <evidence with time and signal> <why it matters / what to check>
- ...

<Limits: what is outside the window; that the reason for the capture is unknown unless recorded.>
```

## Markdown report template (`<recording>_report.md`)

```markdown
# AGV recording analysis: <recording file name>

| | |
|---|---|
| Vehicle | <ID> |
| Window | <start> – <end> (<zone>), <duration> s (<UTC start> UTC) |
| Format | <detected format> |
| Software | <core / application / configuration / safety versions> |
| Analysed | <date>, agv-mcap-analysis skill |

## Summary
<the headline paragraph>

## What happened
<the phase paragraphs, as in chat>

## Health
<health paragraph>

## Findings
| Severity | Finding | Evidence | Suggested check |
|---|---|---|---|
| ... | ... | ... | ... |

## Limits of this recording
<limits>

<contents of appendix.md: the per-second timeline table>
```

## Test verdict template

Use this when the user gives a test case or an expected behaviour. One row per expectation.

| # | Expected | Observed | Evidence | Verdict |
|---|---|---|---|---|
| 1 | Stop reaction to E-stop starts within 40 ms | Braking began 0 ms after the E-stop input (±20 ms) | Stop 1: DI_OBR1_EmerStopPshd 0→1 at 13:00:10.000, braking start 13:00:10.000 | INCONCLUSIVE: the resolution (±20 ms) is too coarse to prove < 40 ms with margin |
| 2 | Standstill within 0.5 s | 0.36 s | Stop 1: standstill 13:00:10.360 | PASS |
| 3 | Stopping distance < 300 mm from 800 mm/s | 140 mm | Stop 1 | PASS |

Rules:
- **PASS** only when the observed value meets the limit **including** the resolution (observed + resolution ≤ limit).
- **FAIL** when the observed value misses the limit even after allowing for the resolution.
- **INCONCLUSIVE** when the recording lacks the signal, the event is outside the window, or the resolution is too coarse.
- Quote the evidence: time, signal and value. Name the stop number from the digest.

## Worked example (Ion reach truck, identifiers redacted)

> The recording covers 100 seconds, from 13:06:43 to 13:08:23 Brussels time (12:06:43 UTC). The vehicle is `<VIN>`, a reach truck running
> Ion Core 26.4, the Standard_Reach application, a test configuration and three KAB-SAFE modules on 7.9. In that window
> it picked up a pallet, drove about 1.5 m away, brought it back and put it down in almost the same spot, then started to leave.
> Nothing stopped the truck: no E-stop, no safety stop, no diagnostic faults.
>
> **13:06:43–13:06:58: preparing to pick.** The truck is parked with the brake on, 1.1 m short of the pick location, running order PICK_001,
> which was already running when the recording started. The forks lower from 294 mm to 184 mm, the scan height. The pallet-pocket scanner then reads
> the pallet front: 1,105 mm wide, 7 mm off-centre sideways, 21 mm deep, from one valid scan. The sideshift corrects by 7.5 mm, and the forks
> lower to the 80 mm drive-in height.
>
> **13:06:58–13:07:06: approach.** The truck reverses fork side first about 850 mm at up to 255 mm/s. KAB-SAFE switches between fields
> 114 and 115 with speed. The rear scanner sees the rack inside its field, which is expected, and that field is muted, so the truck doesn't stop.
>
> **13:07:08–13:07:23: entering the pallet.** The forks reach out from retracted (424 mm on the encoder) to extended (about 1 mm) in about 5.5 s.
> The truck then creeps the last 150 mm into the pallet at about 25–35 mm/s, and the approach ends with a normal trajectory break.
>
> ... (lift, leaving, return, put-down, waiting phases) ...
>
> **Worth following up:**
> - **Scanner contamination.** `DI_MS2_ContamWarn` = 1 for the whole recording: Microscan 2's optics need cleaning before it becomes an error stop.
> - **Put-down position check.** At 13:08:09 the lift stopped at about 88 mm against an 80 mm target, failed the check and needed one retry.
> - **Forks-free sensor.** It flickered between occupied and freed, with sentinel readings, during the lift-up and the put-down. It caused no problem here.
>
> The file doesn't say why this window was saved. If a specific complaint is being investigated, it falls outside this window.
