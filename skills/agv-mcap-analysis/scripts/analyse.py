#!/usr/bin/env python3
"""Analyse AGV MCAP recordings and write a facts digest for narration.

Usage:
  python3 analyse.py RECORDING.mcap [MORE.mcap | FOLDER ...] [--out DIR] [--tz Europe/Brussels]
                     [--from 13:07:00 --to 13:08:00] [--profile my_truck.json] [--max-events 400]

Per recording, writes to DIR/<recording name>/ (default DIR: ./mcap_analysis):
  inventory.txt  topics, encodings, detected format
  digest.md      tester summary, stops, flags, event timeline: the facts the narration is written from
  appendix.md    one-row-per-second timeline table for the markdown report
  facts.json     everything in machine-readable form
  + events.log, changes.csv, timeline.csv, ... (see references/formats.md)
With more than one recording, DIR/index.md has one row per recording.

Times for --from/--to: '13:07:20' (wall clock in --tz), '+42.5' (seconds from start) or ISO 8601.
"""
from __future__ import annotations

import sys

if sys.version_info < (3, 9):
    sys.exit("agv-mcap-analysis needs Python 3.9 or newer (found %d.%d)" % sys.version_info[:2])

import argparse  # noqa: E402
import csv  # noqa: E402
import glob  # noqa: E402
import json  # noqa: E402
import os  # noqa: E402
import re  # noqa: E402
import traceback  # noqa: E402
from collections import Counter  # noqa: E402
from statistics import median  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mcap_common import Clock, inventory, load_profile  # noqa: E402
from mcap_inventory import render as render_inventory  # noqa: E402

TIME_KEYS = {"t", "start", "end", "at", "t_brake", "t_standstill", "last_step_t"}


def _jsonable(o, clk):
    if isinstance(o, dict):
        out = {}
        for k, v in o.items():
            if k.startswith("_"):
                continue
            if k in TIME_KEYS and isinstance(v, int) and v > 10**15:
                out[k] = clk.wall(v)
                out[k + "_rel_s"] = round(clk.rel(v), 3)
            else:
                out[k] = _jsonable(v, clk)
        return out
    if isinstance(o, (list, tuple)):
        return [_jsonable(v, clk) for v in o]
    return o


# ------------------------------------------------------------------ digest pieces

def build_events(f: dict, clk) -> list[tuple[int, str, str]]:
    ev = []
    for m in f.get("methods", []):
        if m.get("running_at_start"):
            ev.append((m["start"], "ORDER", f"{m['name']} already running when the recording starts (first step seen: {m['first_step']})"))
        else:
            ev.append((m["start"], "ORDER", f"{m['name']} started"))
        if m.get("end"):
            ev.append((m["end"], "ORDER", f"{m['name']} ended"))
    for s in f.get("method_steps", []):
        ev.append((s["t"], "STEP", f"{s['method']} step {s['step']}: {s['desc']}"))
    for s in f.get("motion_segments", []):
        txt = f"drive {s['direction']}, {s['distance_mm']} mm in {s['duration_s']} s, peak {s['peak_mm_s']} mm/s"
        if s.get("from_xy"):
            txt += f", from {s['from_xy']} to {s['to_xy']}"
        if s.get("heading_deg") is not None:
            txt += f", heading {s['heading_deg']}°"
        if s.get("safety_fields"):
            txt += f", safety fields {s['safety_fields']}"
        ev.append((s["start"], "DRIVE", txt))
    for st in f.get("stops", []):
        if st.get("t_brake"):
            ev.append((st["t_brake"], "STOP", f"braking from {st['speed_mm_s']} mm/s → standstill at {clk.wall(st['t_standstill'])}, "
                                              f"{st['distance_mm']} mm, {st['braking_s']} s [{st['class']}]"))
    for m in f.get("lift_moves", []):
        ev.append((m["start"], "LIFT", f"{m.get('joint', 'lift')} {m['from']} -> {m['to']} mm over {m['duration_s']} s"))
    for e in f.get("lift_events", []):
        if "check" in e["ev"] or "started" in e["ev"]:
            extra = f" (act {e.get('actual')}, sp {e.get('setpoint')})" if e.get("setpoint") is not None else ""
            ev.append((e["t"], "LIFT", e["ev"] + extra))
    for m in f.get("reach_moves", []):
        ev.append((m["start"], "REACH", f"{m.get('joint', 'reach encoder')} {m['from']} -> {m['to']} mm over {m['duration_s']} s"))
    for e in f.get("reach_events", []):
        if e["step"] != "End":
            ev.append((e["t"], "REACH", f"{e['cmd']} commanded"))
    for e in f.get("load_events", []):
        ev.append((e["t"], "LOAD", e["ev"]))
    for s in f.get("scans", []):
        r = "; ".join(f"{k}={v}" for k, v in s["results"].items() if k != "pallet")
        ev.append((s["t"], "SCAN", f"{s['name']}: {r or 'no result lines'}"))
    for p in f.get("positions", []):
        xy = f" x={p['x']} y={p['y']}" if "x" in p else ""
        node = f" node {p['node']}" if "node" in p else ""
        ev.append((p["t"], "POS", f"{p['what']}{xy}{node}"))
    saf = f.get("safety", {})
    for c in saf.get("field_changes", []):
        ev.append((c["t"], "FIELD", f"safety field -> {c['field']} (Vx {c['vx']}, Vy {c['vy']})"))
    for m in saf.get("mute_events", []):
        ev.append((m["t"], "SAFETY", f"{m['zone']}: {m['state']}"))
    for a in saf.get("alarms", []):
        ev.append((a["t"], "ALARM", f"[{a['source']}] {a['text']}"))
    for a in saf.get("other", []):
        ev.append((a["t"], "SAFETY", f"[{a['source']}] {a['text']}"))
    for a in f.get("log_anomalies", []):
        ev.append((a["t"], "LOG", f"{a['level']} [{a['source']}] {a['text'][:200]}"))
    for d in f.get("diagnostics_changes", []):
        ev.append((d["t"], "DIAG", f"{d['key']} level {d['level']}: {d['message']}"))
    for j in f.get("localisation_jumps", [])[:20]:
        ev.append((j["t"], "POS", f"localisation jump of {j['jump_mm']} mm (ignored as motion)"))
    ev.sort(key=lambda e: e[0])
    return ev


def tester_summary(f: dict, clk) -> list[str]:
    L = ["## Tester summary\n", "| Item | Result |", "|---|---|"]
    ms = f.get("methods", [])
    if ms:
        parts = []
        for m in ms:
            end = clk.wall(m["end"], False) if m.get("end") else "…"
            note = []
            if m.get("running_at_start"):
                note.append("running at start")
            if m.get("running_at_end"):
                note.append("still running at end")
            parts.append(f"{m['name']} {clk.wall(m['start'], False)}–{end}" + (f" ({', '.join(note)})" if note else ""))
        L.append(f"| Orders | {'; '.join(parts)} |")
    segs = f.get("motion_segments", [])
    if segs:
        L.append(f"| Driving | {len(segs)} segments, {sum(s['distance_mm'] for s in segs) / 1000:.2f} m, peak {max(s['peak_mm_s'] for s in segs)} mm/s |")
    stops = [s for s in f.get("stops", []) if s.get("t_brake")]
    if stops or f.get("stops"):
        c = Counter(s["class"] for s in stops)
        moving = any(not s.get("t_brake") for s in f.get("stops", []))
        L.append(f"| Stops | {len(stops)} stops: " + ", ".join(f"{n} {k}" for k, n in c.items())
                 + ("; still moving when the recording ends" if moving else "") + " |")
    saf = f.get("safety", {})
    fl = " ".join(x["what"] for x in f.get("flags", []))
    estop = "**YES**" if "emergency stop button pressed" in fl else "no"
    chain = "**YES**" if "E-stop chain open" in fl else "no"
    if f["format"] == "ion-csvtomcap":
        L.append(f"| Safety | E-stop pressed: {estop}; E-stop chain opened: {chain}; KAB-SAFE alarms: {len(saf.get('alarms', []))}; "
                 f"field switches: {len(saf.get('field_changes', []))}; muting events: {len(saf.get('mute_events', []))} |")
    sev = {k: sum(1 for x in f.get("flags", []) if x["severity"] == k) for k in ("high", "medium", "low")}
    L.append(f"| Flags | high {sev['high']} · medium {sev['medium']} · low {sev['low']} |")
    if f.get("speed_resolution_ms"):
        L.append(f"| Timing resolution | speed sampled every ~{f['speed_resolution_ms']} ms → stop timings ±{f['speed_resolution_ms']} ms |")
    dq = len(f.get("data_quality", [])) + len(f.get("section_errors", []))
    L.append(f"| Data quality | {'OK' if not dq else f'{dq} issue(s), see Data quality'} |")
    return L


def group_flags(flags: list[dict], keep: int = 3) -> list[str]:
    """List flags; repeated flags of the same shape are collapsed into one line with a count and examples."""
    groups: dict = {}
    for x in flags:
        key = (x["severity"], re.sub(r"\d+(\.\d+)?", "N", x["what"]))
        groups.setdefault(key, []).append(x["what"])
    out = []
    for (sev, _), items in groups.items():
        if len(items) <= keep:
            out += [f"- **{sev}**: {w}" for w in items]
        else:
            out.append(f"- **{sev}** ×{len(items)}: {items[0]}  …  last: {items[-1]}")
    return out


def stop_statistics(stops: list[dict]) -> list[str]:
    """Per stop class: count and min / median / max of the key measurements (repeatability across runs)."""
    by = {}
    for s in stops:
        if s.get("t_brake"):
            by.setdefault(s["class"], []).append(s)
    if not by:
        return []

    def mmm(vals):
        vals = [v for v in vals if v is not None]
        if not vals:
            return "–"
        med = median(vals)
        med = round(med, 3) if isinstance(med, float) else med
        return f"{min(vals)} / {med:g} / {max(vals)}"
    L = ["\n## Stop statistics (min / median / max)\n",
         "| class | n | speed at braking mm/s | braking s | distance mm | peak decel m/s² | trigger→standstill ms |",
         "|---|---|---|---|---|---|---|"]
    for cls, ss in by.items():
        L.append(f"| {cls} | {len(ss)} | {mmm([s['speed_mm_s'] for s in ss])} | {mmm([s['braking_s'] for s in ss])} | "
                 f"{mmm([s['distance_mm'] for s in ss])} | {mmm([s.get('peak_decel_m_s2') for s in ss])} | "
                 f"{mmm([s.get('trigger_to_standstill_ms') for s in ss])} |")
    return L


def stops_table(f: dict, clk, max_rows: int = 60) -> list[str]:
    st = f.get("stops", [])
    if not st:
        return []
    L = ["\n## Stops (raw speed samples)\n",
         "| # | braking start | standstill | class | from mm/s | braking s | distance mm | mean / peak decel m/s² | first trigger | trigger→braking ms | trigger→standstill ms | commanded vs actual (25/50/75 %) |",
         "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    shown = st if len(st) <= max_rows else [s for s in st if s["class"] != "planned"][:max_rows]
    for i, s in enumerate(st, 1):
        if s not in shown:
            continue
        if not s.get("t_brake"):
            L.append(f"| {i} | – | – | {s['class']} | {s.get('speed_mm_s')} | | | | | | | |")
            continue
        cls = s["class"] + (" (momentary)" if s.get("note") else "")
        L.append(f"| {i} | {clk.wall(s['t_brake'])} | {clk.wall(s['t_standstill'])} | {cls} | {s['speed_mm_s']} | {s['braking_s']} | "
                 f"{s['distance_mm']} | {s.get('mean_decel_m_s2')} / {s.get('peak_decel_m_s2')} | {s.get('first_trigger', '–')} | "
                 f"{s.get('trigger_to_braking_ms', '–')} | {s.get('trigger_to_standstill_ms', '–')} | {s.get('commanded_vs_actual_mm_s', '–')} |")
    if len(shown) < len(st):
        L.append(f"\n_{len(st) - len(shown)} more stops (planned stops first to be hidden): `query.py <folder> stops` lists all._")
    L += stop_statistics(st)
    L.append("")
    for i, s in enumerate(st, 1):
        if s not in shown:
            continue
        bits = [s["note"]] if s.get("note") else []
        bits += [f"{clk.wall(t['t'])} {t['kind']}: {t['text']}" for t in s.get("triggers", [])]
        bits += [f"{clk.wall(p['t'])} planned: {p['text']}" for p in s.get("planned_markers", [])]
        if bits:
            L.append(f"- Stop {i} context: " + "; ".join(bits[:8]))
    res = f.get("speed_resolution_ms")
    L.append(f"\n_Timing resolution: the speed signal updates every ~{res} ms, so every time above is ±{res} ms. "
             f"Braking start = last sample at cruise speed; standstill = first sample ≤ standstill threshold._")
    return L


def render_digest(f: dict, inv: dict, out_dir: str, max_events: int, window) -> str:
    clk = f["_clock"]
    L = [f"# Facts digest: {os.path.basename(inv['path'])}\n",
         f"- Format: **{f['format']}** ({'; '.join(inv['format_evidence'])})",
         f"- Window: {f['recording']['start']} → {f['recording']['end']} ({f['recording']['duration_s']} s); times below in {f['tz']}",
         f"- Messages: {inv['message_count']} on {len(inv['channels'])} topics",
         f"- Profile: {f.get('profile')}"]
    if window:
        L.append(f"- **Zoomed to {clk.wall(window[0])} – {clk.wall(window[1])}**: events, drives and stops outside this window are omitted; "
                 "the tester summary and flags still cover the whole recording")
    for k in ("speed_source", "units_note"):
        if f.get(k):
            L.append(f"- {k.replace('_', ' ').capitalize()}: {f[k]}")
    L.append("")
    L += tester_summary(f, clk)

    def inw(t):
        return window is None or (t is not None and window[0] <= t <= window[1])

    if window:
        f = dict(f)
        f["stops"] = [s for s in f.get("stops", []) if inw(s.get("t_standstill")) or inw(s.get("t_brake"))]
        f["motion_segments"] = [s for s in f.get("motion_segments", []) if s["end"] >= window[0] and s["start"] <= window[1]]
    L += stops_table(f, clk)

    L.append("\n## Flags\n")
    L += group_flags(f.get("flags", [])) or ["- none detected by the automatic checks"]

    dq = f.get("data_quality", []) + [f"analysis section failed: {e}" for e in f.get("section_errors", [])]
    L.append("\n## Data quality\n")
    L += [f"- {d}" for d in dq] or ["- no problems found reading the recording"]

    if f.get("conventions"):
        L.append("\n## Conventions used (from the profile; [verify] = inferred, confirm on this truck)\n")
        L += [f"- {k}: {v}" for k, v in f["conventions"].items()]
    if f.get("system_info"):
        L.append("\n## System\n")
        L += [f"- {s}" for s in f["system_info"]]

    ev = [e for e in build_events(f, clk) if inw(e[0])]
    L.append(f"\n## Event timeline ({len(ev)} events)\n")
    if len(ev) > max_events:
        keep = {"ORDER", "DRIVE", "STOP", "LIFT", "REACH", "LOAD", "ALARM", "LOG", "DIAG"}
        ev2 = [e for e in ev if e[1] in keep]
        L.append(f"_Condensed: {len(ev) - len(ev2)} STEP/FIELD/SCAN/SAFETY/POS events omitted (see events.log, safety.log)._\n")
        if len(ev2) > max_events:
            L.append(f"_Still {len(ev2)} events: showing the first and last {max_events // 2}. Zoom in with --from/--to, "
                     "or use query.py around <time>._\n")
            ev2 = ev2[: max_events // 2] + [(ev2[max_events // 2][0], "…", f"{len(ev2) - max_events} events omitted")] + ev2[-max_events // 2:]
        ev = ev2
    L.append("```")
    L += [f"{clk.wall(t)}  {cat:6} {txt}" for t, cat, txt in ev]
    L.append("```")

    if f.get("motion_segments"):
        L += ["\n## Motion segments\n", "| start | end | direction | distance mm | peak mm/s | from | to | fields |", "|---|---|---|---|---|---|---|---|"]
        for s in f["motion_segments"]:
            L.append(f"| {clk.wall(s['start'], False)} | {clk.wall(s['end'], False)} | {s['direction']} | {s['distance_mm']} | "
                     f"{s['peak_mm_s']} | {s.get('from_xy', '')} | {s.get('to_xy', '')} | {s.get('safety_fields', '')} |")
    for name in ("lift_moves", "reach_moves"):
        moves = [m for m in f.get(name, []) if inw(m["start"])]
        if moves:
            L += [f"\n## {name.replace('_', ' ').title()}\n", "| start | end | from mm | to mm | s |", "|---|---|---|---|---|"]
            L += [f"| {clk.wall(m['start'], False)} | {clk.wall(m['end'], False)} | {m['from']} | {m['to']} | {m['duration_s']} |" for m in moves]
    scans = [s for s in f.get("scans", []) if inw(s["t"])]
    if scans:
        L.append("\n## Load / pallet scans\n")
        for s in scans:
            L.append(f"- {clk.wall(s['t'])} {s['name']}")
            L += [f"  - {k}: {v}" for k, v in s["results"].items()]
    saf = f.get("safety", {})
    if any(saf.values()):
        L.append("\n## Safety (KAB-SAFE)\n")
        fc = [c for c in saf.get("field_changes", []) if inw(c["t"])]
        if fc:
            L.append("- Field sequence: " + " → ".join(f"{c['field']}@{clk.wall(c['t'], False)}" for c in fc))
        zones = {}
        for m in saf.get("mute_events", []):
            if inw(m["t"]):
                zones.setdefault(m["zone"], []).append(f"{m['state']}@{clk.wall(m['t'], False)}")
        L += [f"- {z}: " + ", ".join(evs) for z, evs in zones.items()]
        L += [f"- ALARM {clk.wall(a['t'])}: {a['text']}" for a in saf.get("alarms", []) if inw(a["t"])]
    if f.get("health"):
        L.append("\n## Health\n")
        L += [f"- {k}: {v}" for k, v in f["health"].items()]
    trans = [x for x in f.get("io_transitions", []) if isinstance(x["changes"], list)]
    if trans:
        L.append("\n## Boolean I/O transitions\n")
        for x in trans:
            ch = [(t, v) for t, v in x["changes"] if inw(t)]
            if ch:
                L.append(f"- {x['key']}: " + " ".join(f"{clk.wall(t, False)}={v}" for t, v in ch[:16]))
    if f.get("log_levels"):
        L.append(f"\n## Log levels\n\n- {f['log_levels']}")
    if f.get("log_suppressed"):
        L.append("\n## Repetitive log lines (summarised, not in events.log)\n")
        L += [f"- {s['count']}× [{s['source']}] {s['template']}" for s in f["log_suppressed"]]
    L.append("\n## Artefacts\n")
    L += [f"- {n}" for n in sorted(os.listdir(out_dir))]
    L.append("\nFollow-up questions: `python3 scripts/query.py <this folder> around <time>` · `signal <name>` · `grep <text>` · `stops`")
    return "\n".join(L) + "\n"


def render_appendix(out_dir: str, max_rows: int = 180) -> str:
    p = os.path.join(out_dir, "timeline.csv")
    if not os.path.exists(p):
        return ""
    rows = list(csv.reader(open(p)))
    if len(rows) < 2:
        return ""
    head, body = rows[0], rows[1:]
    step = max(1, -(-len(body) // max_rows))
    L = [f"## Appendix: timeline ({'every second' if step == 1 else f'every {step} s'})\n",
         "| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    L += ["| " + " | ".join(r) + " |" for r in body[::step]]
    return "\n".join(L) + "\n"


# ------------------------------------------------------------------ driver

def analyse_one(path: str, out: str, a) -> dict:
    os.makedirs(out, exist_ok=True)
    inv = inventory(path)
    with open(os.path.join(out, "inventory.txt"), "w") as fh:
        fh.write(render_inventory(inv, a.tz) + "\n")
    row = {"recording": os.path.basename(path), "format": inv["format"], "duration_s": inv["duration_s"], "out": out}
    if not inv["start_ns"]:
        reason = f" ({'; '.join(inv['warnings'])})" if inv.get("warnings") else ""
        row["error"] = f"no readable messages{reason}"
        return row
    if inv["format"] == "ion-csvtomcap":
        from extract_ion import extract
    elif inv["format"] in ("ros1", "ros2", "protobuf", "json"):
        from extract_generic import extract
    else:
        row["error"] = "no decoder for this format: inventory only (see references/formats.md)"
        return row
    profile = load_profile(inv["format"], a.profile)
    facts = extract(path, inv, out, a.tz, profile)
    clk: Clock = facts["_clock"]
    window = None
    if a.start or a.end:
        window = (clk.parse(a.start) if a.start else inv["start_ns"], clk.parse(a.end) if a.end else inv["end_ns"])
    with open(os.path.join(out, "facts.json"), "w") as fh:
        json.dump(_jsonable(facts, clk), fh, indent=1, default=str)
    with open(os.path.join(out, "appendix.md"), "w") as fh:
        fh.write(render_appendix(out))
    with open(os.path.join(out, "digest.md"), "w") as fh:
        fh.write(render_digest(facts, inv, out, a.max_events, window))
    sev = Counter(x["severity"] for x in facts.get("flags", []))
    cls = Counter(s["class"] for s in facts.get("stops", []) if s.get("t_brake"))
    row.update({"start": facts["recording"]["start"], "orders": ", ".join(m["name"] for m in facts.get("methods", [])) or "–",
                "drives": len(facts.get("motion_segments", [])),
                "stops": ", ".join(f"{n} {k}" for k, n in cls.items()) or "–",
                "flags": f"{sev.get('high', 0)}/{sev.get('medium', 0)}/{sev.get('low', 0)}",
                "data_quality": len(facts.get("data_quality", [])) + len(facts.get("section_errors", []))})
    return row


def expand(inputs: list[str]) -> list[str]:
    out = []
    for p in inputs:
        if os.path.isdir(p):
            out += sorted(glob.glob(os.path.join(p, "**", "*.mcap"), recursive=True))
        else:
            out.append(p)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("inputs", nargs="+", help=".mcap files and/or folders")
    ap.add_argument("--out", help="output folder (default ./mcap_analysis)")
    ap.add_argument("--tz", default="UTC", help="IANA zone for wall-clock times, e.g. Europe/Brussels")
    ap.add_argument("--from", dest="start", help="zoom start: 13:07:20, +42.5 or ISO time")
    ap.add_argument("--to", dest="end", help="zoom end")
    ap.add_argument("--profile", help="vehicle profile JSON (see profiles/)")
    ap.add_argument("--max-events", type=int, default=400)
    a = ap.parse_args()

    files = expand(a.inputs)
    if not files:
        sys.exit("no .mcap files found")
    root = a.out or "mcap_analysis"
    rows = []
    for path in files:
        name = os.path.splitext(os.path.basename(path))[0]
        out = os.path.join(root, name) if (len(files) > 1 or not a.out) else a.out
        try:
            row = analyse_one(path, out, a)
        except Exception as e:  # one broken file must not stop a batch
            row = {"recording": os.path.basename(path), "error": f"{type(e).__name__}: {e}", "out": out}
            traceback.print_exc()
        rows.append(row)
        if row.get("error"):
            print(f"{row['recording']}: {row['error']}")
        else:
            print(f"{row['recording']}: format={row['format']} duration={row['duration_s']}s stops={row['stops']} "
                  f"flags(h/m/l)={row['flags']} data-quality issues={row['data_quality']}\n  digest: {os.path.join(out, 'digest.md')}")
    if len(files) > 1:
        os.makedirs(root, exist_ok=True)
        L = ["# Recording index\n", "| recording | format | start | duration s | orders | drives | stops | flags h/m/l | data quality | digest |",
             "|---|---|---|---|---|---|---|---|---|---|"]
        for r in rows:
            if r.get("error"):
                L.append(f"| {r['recording']} | {r.get('format', '?')} | | {r.get('duration_s', '')} | | | | | **{r['error']}** | |")
            else:
                L.append(f"| {r['recording']} | {r['format']} | {r['start']} | {r['duration_s']} | {r['orders']} | {r['drives']} | "
                         f"{r['stops']} | {r['flags']} | {r['data_quality']} | {os.path.relpath(os.path.join(r['out'], 'digest.md'), root)} |")
        with open(os.path.join(root, "index.md"), "w") as fh:
            fh.write("\n".join(L) + "\n")
        print(f"index: {os.path.join(root, 'index.md')}")


if __name__ == "__main__":
    main()
