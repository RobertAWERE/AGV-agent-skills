#!/usr/bin/env python3
"""Analyse an AGV MCAP recording and write a facts digest for narration.

Usage:
  python3 analyse.py RECORDING.mcap [--out DIR] [--tz Europe/Brussels] [--max-events 400]

Writes to DIR (default: ./mcap_analysis/<recording name>/):
  inventory.txt  topics, encodings, detected format
  digest.md      the facts the narration is written from (read this first)
  appendix.md    one-row-per-second timeline table for the markdown report
  facts.json     everything in machine-readable form
  + format-specific artefacts (events.log, safety.log, changes.csv, timeline.csv, ...)
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mcap_common import inventory  # noqa: E402
from mcap_inventory import render as render_inventory  # noqa: E402

TIME_KEYS = {"t", "start", "end", "at"}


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
    if isinstance(o, int) and o > 10**15:
        return clk.wall(o)
    return o


def build_events(f: dict, clk) -> list[tuple[int, str, str]]:
    ev = []
    for i, m in enumerate(f.get("methods", [])):
        if i == 0 and not m.get("begin_seen") and m.get("first_step", 0) > 10:
            ev.append((m["start"], "METHOD", f"{m['name']} already running when the recording starts (first step seen: {m['first_step']})"))
        else:
            ev.append((m["start"], "METHOD", f"{m['name']} started"))
        if m.get("end"):
            ev.append((m["end"], "METHOD", f"{m['name']} ended"))
    for s in f.get("method_steps", []):
        ev.append((s["t"], "STEP", f"{s['method']} step {s['step']}: {s['desc']}"))
    for s in f.get("motion_segments", []):
        txt = (f"drive {s['direction']}, {s['distance_mm']} mm in {s['duration_s']} s, peak {s['peak_mm_s']} mm/s")
        if s.get("from_xy"):
            txt += f", from {s['from_xy']} to {s['to_xy']}"
        if s.get("heading_deg") is not None:
            txt += f", heading {s['heading_deg']}°"
        if s.get("safety_fields"):
            txt += f", safety fields {s['safety_fields']}"
        ev.append((s["start"], "DRIVE", txt))
        ev.append((s["end"], "DRIVE", "stopped"))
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
    for a in saf.get("alarms", []) + saf.get("other", []):
        ev.append((a["t"], "SAFETY", f"[{a['source']}] {a['text']}"))
    for a in f.get("log_anomalies", []):
        ev.append((a["t"], "LOG", f"{a['level']} [{a['source']}] {a['text'][:200]}"))
    for d in f.get("diagnostics_changes", []):
        ev.append((d["t"], "DIAG", f"{d['key']} level {d['level']}: {d['message']}"))
    ev.sort(key=lambda e: e[0])
    return ev


def render_digest(f: dict, inv: dict, out_dir: str, max_events: int) -> str:
    clk = f["_clock"]
    L = []
    L.append(f"# Facts digest: {os.path.basename(inv['path'])}\n")
    L.append(f"- Format: **{f['format']}** ({'; '.join(inv['format_evidence'])})")
    L.append(f"- Window: {f['recording']['start']} → {f['recording']['end']} ({f['recording']['duration_s']} s); times below in {f['tz']}")
    L.append(f"- Messages: {inv['message_count']} on {len(inv['channels'])} topics")
    if f.get("speed_source"):
        L.append(f"- Speed source: {f['speed_source']}")
    if f.get("system_info"):
        L.append("\n## System\n")
        L += [f"- {s}" for s in f["system_info"]]

    L.append("\n## Flags\n")
    if f.get("flags"):
        L += [f"- **{x['severity']}**: {x['what']}" for x in f["flags"]]
    else:
        L.append("- none detected by the automatic checks")

    ev = build_events(f, clk)
    L.append(f"\n## Event timeline ({len(ev)} events)\n")
    if len(ev) > max_events:
        keep = {"METHOD", "DRIVE", "LIFT", "REACH", "LOAD", "SAFETY", "LOG", "DIAG", "POS"}
        ev2 = [e for e in ev if e[1] in keep]
        L.append(f"_Condensed: {len(ev) - len(ev2)} STEP/FIELD/SCAN events omitted; see events.log and safety.log._\n")
        ev = ev2[:max_events]
        if len(ev2) > max_events:
            L.append(f"_Truncated to the first {max_events} events; re-run with --max-events or a narrower window._\n")
    L.append("```")
    for t, cat, txt in ev:
        L.append(f"{clk.wall(t)}  {cat:6} {txt}")
    L.append("```")

    if f.get("motion_segments"):
        L.append("\n## Motion segments\n")
        L.append("| start | end | dir | distance mm | peak mm/s | from | to | fields |")
        L.append("|---|---|---|---|---|---|---|---|")
        for s in f["motion_segments"]:
            L.append(f"| {clk.wall(s['start'], False)} | {clk.wall(s['end'], False)} | {s['direction']} | {s['distance_mm']} | "
                     f"{s['peak_mm_s']} | {s.get('from_xy', '')} | {s.get('to_xy', '')} | {s.get('safety_fields', '')} |")
    for name in ("lift_moves", "reach_moves"):
        if f.get(name):
            L.append(f"\n## {name.replace('_', ' ').title()}\n")
            L.append("| start | end | from | to | s |")
            L.append("|---|---|---|---|---|")
            for m in f[name]:
                L.append(f"| {clk.wall(m['start'], False)} | {clk.wall(m['end'], False)} | {m['from']} | {m['to']} | {m['duration_s']} |")
    if f.get("scans"):
        L.append("\n## Load / pallet scans\n")
        for s in f["scans"]:
            L.append(f"- {clk.wall(s['t'])} {s['name']}")
            for k, v in s["results"].items():
                L.append(f"  - {k}: {v}")
    saf = f.get("safety", {})
    if any(saf.values()):
        L.append("\n## Safety (KAB-SAFE)\n")
        fc = saf.get("field_changes", [])
        if fc:
            L.append("- Field sequence: " + " → ".join(f"{c['field']}@{clk.wall(c['t'], False)}" for c in fc))
        zones = {}
        for m in saf.get("mute_events", []):
            zones.setdefault(m["zone"], []).append(f"{m['state']}@{clk.wall(m['t'], False)}")
        for z, evs in zones.items():
            L.append(f"- {z}: " + ", ".join(evs))
        if saf.get("alarms"):
            L += [f"- ALARM {clk.wall(a['t'])}: {a['text']}" for a in saf["alarms"]]
    if f.get("health"):
        L.append("\n## Health\n")
        for k, v in f["health"].items():
            L.append(f"- {k}: {v}")
    trans = [x for x in f.get("io_transitions", []) if isinstance(x["changes"], list)]
    if trans:
        L.append("\n## Boolean I/O transitions\n")
        for x in trans:
            L.append(f"- {x['key']}: " + " ".join(f"{clk.wall(t, False)}={v}" for t, v in x["changes"][:16]))
    if f.get("log_levels"):
        L.append(f"\n## Log levels\n\n- {f['log_levels']}")
    if f.get("log_suppressed"):
        L.append("\n## Repetitive log lines (summarised, not in events.log)\n")
        L += [f"- {s['count']}× [{s['source']}] {s['template']}" for s in f["log_suppressed"]]
    L.append("\n## Artefacts\n")
    L += [f"- {n}" for n in sorted(os.listdir(out_dir))]
    return "\n".join(L) + "\n"


def render_appendix(out_dir: str, max_rows: int = 180) -> str:
    p = os.path.join(out_dir, "timeline.csv")
    if not os.path.exists(p):
        return ""
    rows = list(csv.reader(open(p)))
    head, body = rows[0], rows[1:]
    step = max(1, -(-len(body) // max_rows))
    L = [f"## Appendix: timeline ({'every second' if step == 1 else f'every {step} s'})\n",
         "| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    L += ["| " + " | ".join(r) + " |" for r in body[::step]]
    return "\n".join(L) + "\n"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mcap")
    ap.add_argument("--out")
    ap.add_argument("--tz", default="UTC", help="IANA zone for wall-clock times, e.g. Europe/Brussels")
    ap.add_argument("--max-events", type=int, default=400)
    a = ap.parse_args()

    name = os.path.splitext(os.path.basename(a.mcap))[0]
    out = a.out or os.path.join("mcap_analysis", name)
    os.makedirs(out, exist_ok=True)
    inv = inventory(a.mcap)
    with open(os.path.join(out, "inventory.txt"), "w") as fh:
        fh.write(render_inventory(inv, a.tz) + "\n")
    if not inv["start_ns"]:
        reason = f" File looks truncated ({inv['truncated']}); data in an incomplete final chunk cannot be recovered." if inv.get("truncated") else ""
        print(f"Recording has no readable messages.{reason}")
        return
    if inv["format"] == "ion-csvtomcap":
        from extract_ion import extract
    elif inv["format"] in ("ros1", "ros2", "protobuf", "json"):
        from extract_generic import extract
    else:
        print(render_inventory(inv, a.tz))
        print("\nNo decoder for this format: inventory only (see references/formats.md).")
        return
    facts = extract(a.mcap, inv, out, a.tz)
    clk = facts["_clock"]
    with open(os.path.join(out, "facts.json"), "w") as fh:
        json.dump(_jsonable(facts, clk), fh, indent=1, default=str)
    with open(os.path.join(out, "appendix.md"), "w") as fh:
        fh.write(render_appendix(out))
    digest = render_digest(facts, inv, out, a.max_events)
    with open(os.path.join(out, "digest.md"), "w") as fh:
        fh.write(digest)
    print(f"format={inv['format']} duration={inv['duration_s']}s flags={len(facts.get('flags', []))}")
    print(f"digest: {os.path.join(out, 'digest.md')}")


if __name__ == "__main__":
    main()
