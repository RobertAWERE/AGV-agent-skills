#!/usr/bin/env python3
"""Ask follow-up questions of an analysed recording (the folder analyse.py wrote).

  query.py OUT around TIME [--window 2]      everything that happened within ±window s of TIME
  query.py OUT signal PATTERN [--from T --to T] [--limit 200]
                                              value changes of signals whose name contains PATTERN
  query.py OUT signals [PATTERN]              list the signal names available (with change counts)
  query.py OUT grep REGEX                     search events.log and safety.log
  query.py OUT stops                          the stop table with triggers and context

TIME: '13:07:23' or '13:07:23.450' (wall clock in the zone used by analyse.py), '+42.5' (seconds from start) or ISO 8601.
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import os
import re
import signal
import sys
from collections import Counter

if hasattr(signal, "SIGPIPE"):  # quiet exit when piped into head/less
    signal.signal(signal.SIGPIPE, signal.SIG_DFL)

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mcap_common import Clock  # noqa: E402


def load(out):
    p = os.path.join(out, "facts.json")
    if not os.path.exists(p):
        sys.exit(f"{out} has no facts.json: run analyse.py first")
    facts = json.load(open(p))
    start = dt.datetime.fromisoformat(facts["recording"]["start"])
    clk = Clock(int(start.timestamp() * 1e9), facts.get("tz", "UTC"))
    return facts, clk


def to_rel(s, clk):
    return clk.rel(clk.parse(s))


def log_lines(out):
    for name in ("events.log", "safety.log"):
        p = os.path.join(out, name)
        if os.path.exists(p):
            for line in open(p, encoding="utf-8", errors="replace"):
                m = re.match(r"\+(\d+\.\d+)\s+(\S+)\s+(.*)$", line.rstrip("\n"))
                if m:
                    yield float(m.group(1)), m.group(2), name.split(".")[0], m.group(3)


def changes(out):
    p = os.path.join(out, "changes.csv")
    if os.path.exists(p):
        with open(p, newline="") as fh:
            for r in csv.DictReader(fh):
                yield float(r["t_rel_s"]), r["wall"], r["topic"], r["key"], r["value"]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out")
    ap.add_argument("cmd", choices=["around", "signal", "signals", "grep", "stops"])
    ap.add_argument("arg", nargs="?")
    ap.add_argument("--window", type=float, default=2.0)
    ap.add_argument("--from", dest="start")
    ap.add_argument("--to", dest="end")
    ap.add_argument("--limit", type=int, default=200)
    ap.add_argument("--all-signals", action="store_true", help="around: include numeric signals too (default: events, safety, on/off signals)")
    a = ap.parse_args()
    facts, clk = load(a.out)

    if a.cmd == "around":
        if not a.arg:
            sys.exit("around needs a time, e.g. 13:07:23 or +42.5")
        c = to_rel(a.arg, clk)
        lo, hi = c - a.window, c + a.window
        rows = [(t, w, src, txt) for t, w, src, txt in log_lines(a.out) if lo <= t <= hi]
        inwin = [(t, w, k, v) for t, w, tp, k, v in changes(a.out) if lo <= t <= hi]
        per_key = Counter(k for _, _, k, _ in inwin)
        hidden = set()
        for t, w, k, v in inwin:
            is_bool = str(v).strip() in ("0", "1", "0.000000", "1.000000", "True", "False", "0.0", "1.0")
            # default: on/off signals that change only a few times here (real state changes, not heartbeats)
            if a.all_signals or (is_bool and per_key[k] <= 4):
                rows.append((t, w, "signal", f"{k} = {v}"))
            else:
                hidden.add(k)
        rows.sort()
        print(f"# ±{a.window} s around {clk.wall(clk.parse(a.arg))}: {len(rows)} lines (events, safety, on/off signals)"
              + (f"; {len(hidden)} numeric or fast-toggling signals hidden, add --all-signals" if hidden else ""))
        for t, w, src, txt in rows[: a.limit * 3]:
            print(f"{w}  {src:7} {txt}")
    elif a.cmd == "signal":
        if not a.arg:
            sys.exit("signal needs a name or part of one")
        lo = to_rel(a.start, clk) if a.start else -1e18
        hi = to_rel(a.end, clk) if a.end else 1e18
        keys, shown, before = set(), 0, {}
        for t, w, tp, k, v in changes(a.out):
            if a.arg.lower() not in k.lower():
                continue
            keys.add(k)
            if t < lo:
                before[k] = (w, v)
            elif t <= hi and shown < a.limit:
                print(f"{w}  {k} = {v}")
                shown += 1
        if not keys:
            print(f"no signal matching {a.arg!r}; try: query.py {a.out} signals {a.arg[:4]}")
        elif shown == 0:
            for k in sorted(keys):
                if k in before:
                    print(f"no change in the window; {k} = {before[k][1]} since {before[k][0]}")
                else:
                    print(f"no change of {k} in the window")
        elif shown >= a.limit:
            print(f"... output limited to {a.limit} lines (use --limit or --from/--to)")
    elif a.cmd == "signals":
        cnt = Counter(k for _, _, _, k, _ in changes(a.out) if not a.arg or a.arg.lower() in k.lower())
        for k, n in sorted(cnt.items()):
            print(f"{n:7d}  {k}")
    elif a.cmd == "grep":
        if not a.arg:
            sys.exit("grep needs a pattern")
        rx = re.compile(a.arg, re.I)
        n = 0
        for t, w, src, txt in log_lines(a.out):
            if rx.search(txt):
                print(f"{w}  {src:7} {txt}")
                n += 1
                if n >= a.limit:
                    print(f"... limited to {a.limit} lines")
                    break
    elif a.cmd == "stops":
        st = facts.get("stops", [])
        if not st:
            print("no stops detected")
        res = facts.get("speed_resolution_ms")
        for i, s in enumerate(st, 1):
            if not s.get("t_brake"):
                print(f"{i}. {s['class']} ({s.get('speed_mm_s')} mm/s)")
                continue
            print(f"{i}. {s['class']}: braking {s['t_brake']} from {s['speed_mm_s']} mm/s → standstill {s['t_standstill']}; "
                  f"{s['braking_s']} s, {s['distance_mm']} mm, decel mean {s.get('mean_decel_m_s2')} / peak {s.get('peak_decel_m_s2')} m/s²")
            if s.get("note"):
                print(f"   {s['note']}")
            if s.get("first_trigger"):
                print(f"   first trigger: {s['first_trigger']}; trigger→braking {s['trigger_to_braking_ms']} ms; "
                      f"trigger→standstill {s['trigger_to_standstill_ms']} ms (±{res} ms)")
            if s.get("commanded_vs_actual_mm_s"):
                print(f"   commanded vs actual at 25/50/75 % of braking: {s['commanded_vs_actual_mm_s']}")
            for tr in s.get("triggers", []):
                print(f"   {tr['t']} {tr['kind']}: {tr['text']}")
            for pm in s.get("planned_markers", []):
                print(f"   {pm['t']} planned: {pm['text']}")


if __name__ == "__main__":
    main()
