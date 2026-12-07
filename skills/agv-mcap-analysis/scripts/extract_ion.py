"""Extractor for the Ion Core "CSVtoMCAP" export (KAB-PC / KAB-SAFE AGVs).

Every analysis section runs in isolation (mcap_common.guarded): a failure in one is recorded under
facts['section_errors'] and the others still produce results.

Artefacts in the output folder:
  events.log      application log (/log), spam templates removed; each line starts with +seconds and wall time
  safety.log      KAB-SAFE events (/x90), same line format
  changes.csv     every value change on /DI /DO /NI /NO /diagnostics (t_rel_s, wall, topic, key, value)
  timeline.csv    one row per second: speed, pose, lift, reach, steer, safety field, distance to do
  parameters.csv  /ensvar parameter snapshot
"""
from __future__ import annotations

import csv
import json
import os
import re
from array import array
from bisect import bisect_right
from collections import Counter, defaultdict

from mcap.reader import make_reader

from mcap_common import Clock, _safe_iter, guarded, num
from stops import classify_commanded, find_stops

TEMP_PAT = re.compile(r"Temp", re.I)
FAULT_PAT = re.compile(r"(ContamErr|ContamWarn|DeviceErr|ProcessError|EmerStopPshd|BRAKE_ERROR|_ERR\b|Error|Fault|"
                       r"OVERFLOW|UNDERFLOW|SRDO_ERR|COLLISION|EmcyHigh|EmcyLow|REBOOT_TMO)", re.I)
WATCHDOG_PAT = re.compile(r"WATCHDOG|SAFETY_WD", re.I)
SKIP_TOPICS_HEAVY = {"/site", "/agv", "/tf"}  # map, footprint and 100 Hz transforms: not needed for narration

RX = {
    "step": re.compile(r"Method executing Method : (?P<meth>\S+) , Step (?P<step>\d+): (?P<desc>.*)"),
    "meth_begin": re.compile(r"MethMngr:begin .*LocationNodeIdx=(?P<a>-?\d+), (?P<b>-?\d+)"),
    "meth_end": re.compile(r"Set end of method (?:End of Method : (?P<meth>\S+)|MethMngr:end .*LocationNodeIdx=(?P<node>-?\d+))"),
    "lift_req": re.compile(r"Lift (?P<n>\d+): Movement Start Requested\. Target: (?P<tgt>-?[\d.]+) mm \(Act: (?P<act>-?[\d.]+)\)"),
    "lift_chk": re.compile(r"Lift (?P<n>\d+): Position Check (?P<res>Success|Failed)(?:.*?Act: (?P<act>-?[\d.]+), Sp: (?P<sp>-?[\d.]+))?"),
    "lift_cmd": re.compile(r"Lift Cmd: (?P<cmd>PickUp|PutDown|Move)\s+Step: (?P<step>Move|End)\b,\s+ActHeight=(?P<h>-?[\d.]+)"),
    "reach_cmd": re.compile(r"Reach Cmd: (?P<cmd>ShiftOut|ShiftIn)\s+Step: (?P<step>Shift out|Shift in|End)"),
    "traject_break": re.compile(r"Traject Break \(ActVel:(?P<v>-?\d+)\)"),
    "event_stop": re.compile(r"EventStop: X=(?P<x>-?\d+) Y=(?P<y>-?\d+) Phi=(?P<phi>-?[\d.]+)"),
    "load_type": re.compile(r"Load Type (?P<t>\w+) was set"),
    "load_sensor": re.compile(r"Load sensor (?P<n>\d+): Load (?P<s>\w+)"),
    "forks_free": re.compile(r"Forks-Free sensor (?P<n>\d+) state: (?P<s>Forks occupied|Forks freed)"),
    "ladarpos": re.compile(r"LadarPos correction average data \S+ NrUpd:\s*(?P<n>\d+) Qual (?P<q>\d+)% Corr\.Lat:\s*(?P<lat>[+-]?\d+), Trans:\s*(?P<tr>[+-]?\d+), Phi:\s*(?P<phi>[+-]?[\d.]+)"),
    "scan_result": re.compile(r"^>>>>>> (?P<k>[^:>]+?):\s+(?P<v>.+)$"),
    "scan_start": re.compile(r"Starting scan (?P<name>.+)$"),
    "loc_pos": re.compile(r"Location Pos\. x = (?P<x>-?\d+)mm\s+y = (?P<y>-?\d+)mm"),
    "agv_pos": re.compile(r"AGV Pos\. x = (?P<x>-?\d+)mm\s+y = (?P<y>-?\d+)mm"),
    "virt_load": re.compile(r"VirtLoadPos X:(?P<x>-?\d+) Y:(?P<y>-?\d+)"),
}
ANOMALY_PAT = re.compile(r"fail|error|fault|abort|time ?out|collision|emergency|e-?stop|retry|retrying|reject|lost|invalid|not ok", re.I)
ANOMALY_IGNORE = re.compile(r"error active: -1|GetDetailError", re.I)
PLANNED_STEP = re.compile(r"Wait|End of method|Scan|Reach|Lift Up|Put load|Ready|Move tilt|sideshift", re.I)
X90 = {
    "field": re.compile(r"Safety field has changed to\s+(?P<f>\d+)\.\s+Vx:\s+(?P<vx>-?\d+)\s+Vy:\s+(?P<vy>-?\d+)"),
    "mute": re.compile(r"^(?P<zone>.+?) (?P<state>no longer muted|no longer infringed|muted|unmuted|infringed)\.?$"),
}
X90_ALARM = re.compile(r"stop|violat|error|fault|fail|timeout|e-?stop|emergency|ss[012]\b|brake|discrepan", re.I)
ROS_LEVEL = {1: "DEBUG", 2: "INFO", 4: "WARN", 8: "ERROR", 16: "FATAL"}
SPAM_LIMIT = 150
# lines that are always kept, however often they repeat (orders, axes, load, scans, localisation, errors)
IMPORTANT = re.compile("|".join(re.sub(r"\(\?P<\w+>", "(?:", r.pattern) for r in RX.values())
                       + r"|Set end of method|due to magic value", re.I)


def _important(level, text) -> bool:
    lv = num(level, 2) or 2
    return lv >= 4 or bool(IMPORTANT.search(text)) or (bool(ANOMALY_PAT.search(text)) and not ANOMALY_IGNORE.search(text))


def _strip_msg(msg: str) -> tuple[str, str]:
    m = re.match(r"(MSG\d+)\s*:\s*(.*)$", msg or "")
    if not m:
        return "", (msg or "").strip()
    return m.group(1), re.sub(r"^Application info\s*", "", m.group(2)).strip()


def _template(s: str) -> str:
    return re.sub(r"-?\d+(\.\d+)?", "N", s)


class Series:
    """Change-only time series (step function)."""

    def __init__(self):
        self.t = array("q")  # compact: 8 bytes per sample
        self.v = array("d")

    def add(self, t: int, v: float):
        if self.v and self.v[-1] == v:
            return
        self.t.append(t)
        self.v.append(v)

    def at(self, t: int):
        i = bisect_right(self.t, t) - 1
        return self.v[i] if i >= 0 else None


def _find(series: dict, names: list[str]):
    for n in names:
        if n in series:
            return n, series[n]
    return None, None


def _segments(sample_t, sample_v, active, merge_gap, min_len):
    runs, start = [], None
    for i, v in enumerate(sample_v):
        on = v is not None and active(v)
        if on and start is None:
            start = i
        if not on and start is not None:
            runs.append([start, i - 1])
            start = None
    if start is not None:
        runs.append([start, len(sample_v) - 1])
    merged = []
    for r in runs:
        if merged and sample_t[r[0]] - sample_t[merged[-1][1]] <= merge_gap:
            merged[-1][1] = r[1]
        else:
            merged.append(r)
    return [(a, b) for a, b in merged if sample_t[b] - sample_t[a] >= min_len]


def extract(path: str, inv: dict, out_dir: str, tz: str | None, profile: dict) -> dict:
    clk = Clock(inv["start_ns"], tz)
    t0, t1 = inv["start_ns"], inv["end_ns"]
    th = profile["thresholds"]
    SIG = profile["signals"]
    facts: dict = {"format": "ion-csvtomcap", "tz": clk.tz_name, "profile": profile.get("name"),
                   "conventions": profile.get("conventions", {}),
                   "recording": {"start": clk.iso(t0), "end": clk.iso(t1), "duration_s": inv["duration_s"]},
                   "data_quality": list(inv.get("warnings", []))}
    if clk.warning:
        facts["data_quality"].append(clk.warning)
    topics_present = {c["topic"] for c in inv["channels"] if c["count"]}

    series: dict[str, Series] = defaultdict(Series)
    full_names = {n for key in profile.get("full_rate_signals", []) for n in SIG.get(key, [])}
    needed = {n for names in SIG.values() for n in names}
    dropped: set = set()
    full: dict[str, Series] = defaultdict(Series)  # every sample, not only changes (needed for stop timing)
    logs, x90, wifi = [], [], []
    system_info, params = [], []
    scan_topics = Counter()
    corrupt = Counter()
    tmpl_count = Counter()
    last_raw: dict = {}

    # ---------------- 1. stream the file once
    def read():
        nonlocal system_info, params
        wanted = [t for t in topics_present if t not in SKIP_TOPICS_HEAVY]
        with open(path, "rb") as f, open(os.path.join(out_dir, "changes.csv"), "w", newline="") as cf:
            cw = csv.writer(cf)
            cw.writerow(["t_rel_s", "wall", "topic", "key", "value"])
            r = make_reader(f)
            for sc, ch, msg in _safe_iter(r, wanted):
                tp = ch.topic
                if tp.startswith("/LDScanLog"):
                    scan_topics[tp] += 1
                    continue
                try:
                    d = json.loads(msg.data)
                    if not isinstance(d, dict):
                        raise ValueError("not an object")
                except Exception:
                    corrupt[tp] += 1
                    continue
                t = msg.log_time
                try:
                    if tp in ("/DI", "/DO", "/NI", "/NO", "/diagnostics"):
                        for st in d.get("status", []) or []:
                            for kv in st.get("values", []) or []:
                                k = str(kv.get("key", ""))
                                k = f"{st.get('hardware_id', '')}.{st.get('name', '')}.{k}" if tp == "/diagnostics" else k.split(" | ")[0]
                                v = kv.get("value")
                                if k in full_names:
                                    fv = num(v)
                                    if fv is not None:
                                        full[k].t.append(t)
                                        full[k].v.append(fv)
                                if last_raw.get((tp, k)) != v:
                                    last_raw[(tp, k)] = v
                                    cw.writerow([f"{clk.rel(t):.3f}", clk.wall(t), tp, k, v])
                                    if k in dropped:
                                        continue
                                    fv = num(v) if isinstance(v, (int, float)) or re.fullmatch(r"\s*-?[\d.eE+-]+\s*", str(v)) else None
                                    if fv is None:
                                        continue
                                    if k not in needed and fv not in (0.0, 1.0) and not TEMP_PAT.search(k):
                                        # high-rate numeric signal nobody analyses: keep it in changes.csv only
                                        dropped.add(k)
                                        series.pop(k, None)
                                        continue
                                    series[k].add(t, fv)
                            if tp == "/diagnostics" and st.get("level", 0) not in (0, None, "0"):
                                logs.append({"t": t, "level": 8, "name": f"diag:{st.get('hardware_id')}", "code": "",
                                             "text": f"{st.get('name')} level {st.get('level')}: {st.get('message')}"})
                    elif tp in ("/log", "/appldia"):
                        code, text = _strip_msg(str(d.get("msg", "")))
                        tk = _template(f"{d.get('name')}|{text}")
                        tmpl_count[tk] += 1
                        if tmpl_count[tk] <= SPAM_LIMIT or _important(d.get("level"), text):  # routine repeats are counted, not stored
                            logs.append({"t": t, "level": d.get("level"), "name": d.get("name"), "code": code, "text": text})
                    elif tp == "/x90":
                        x90.append({"t": t, "level": d.get("level"), "name": d.get("name"), "text": str(d.get("msg") or "").strip()})
                    elif tp == "/wifi_metrics":
                        for s in d.get("status", []) or []:
                            m = s.get("message")
                            if m:
                                wifi.append((t, str(s.get("topic", "")).split(".")[-1], m[0] if isinstance(m, list) else m))
                    elif tp == "/system_info" and not system_info:
                        system_info = [(s.get("key"), s.get("value")) for s in d.get("status", []) or []]
                    elif tp == "/ensvar" and not params:
                        params = d.get("status", []) or []
                except Exception:
                    corrupt[tp] += 1
    guarded(facts, "read recording", read)
    if corrupt:
        facts["data_quality"] += [f"{tp}: {n} corrupt or unreadable messages skipped" for tp, n in corrupt.items()]

    # ---------------- 2. system info + parameters
    def sysinfo():
        keep = re.compile(r"version|Build on|Configuration|Vehicle ID|Run Time|work hours|Core target|KAB-SAFE Id", re.I)
        out, seen = [], set()
        for k, v in system_info:
            v = re.sub(r"\s{2,}", " ", str(v or "").strip())
            if v and keep.search(v) and v not in seen:
                seen.add(v)
                out.append(v)
        facts["system_info"] = out
        if params:
            with open(os.path.join(out_dir, "parameters.csv"), "w", newline="") as pf:
                w = csv.writer(pf)
                w.writerow(["symbol", "internal_value", "unit_value", "description"])
                for p in params:
                    w.writerow([p.get("symbol"), p.get("internalvalue"), p.get("unitvalue"), p.get("description")])
            facts["parameters_count"] = len(params)
    guarded(facts, "system info", sysinfo)

    def line_prefix(t):
        return f"+{clk.rel(t):09.3f} {clk.wall(t)}"

    # ---------------- 3. logs
    important_tmpl = {_template(f"{l['name']}|{l['text']}") for l in logs if _important(l["level"], l["text"])}

    def write_logs():
        spam = {k for k, n in tmpl_count.items() if n > SPAM_LIMIT and k not in important_tmpl}
        facts["log_suppressed"] = [{"template": k.split("|", 1)[1], "source": k.split("|", 1)[0], "count": n}
                                   for k, n in tmpl_count.most_common() if k in spam]
        facts["log_levels"] = dict(Counter(ROS_LEVEL.get(l["level"], str(l["level"])) for l in logs))
        facts["log_lines_total"] = sum(tmpl_count.values())
        with open(os.path.join(out_dir, "events.log"), "w") as ef:
            for l in logs:
                if _template(f"{l['name']}|{l['text']}") in spam and not _important(l["level"], l["text"]):
                    continue
                ef.write(f"{line_prefix(l['t'])} {ROS_LEVEL.get(l['level'], l['level'])!s:5} [{l['name']}] "
                         f"{l['code'] + ' ' if l['code'] else ''}{l['text']}\n")
        with open(os.path.join(out_dir, "safety.log"), "w") as sf:
            for e in x90:
                sf.write(f"{line_prefix(e['t'])} [{e['name']}] {e['text']}\n")
    guarded(facts, "write logs", write_logs)

    # ---------------- 4. structured events from the log
    methods, steps, lift_ev, reach_ev, load_ev, scans, anomalies, loc_corr, positions = ([] for _ in range(9))
    planned_markers: list[tuple[int, str]] = []
    state = {"cur_scan": None, "last_begin": None, "forks_flips": 0}

    def parse_logs():
        spam = {k for k, n in tmpl_count.items() if n > SPAM_LIMIT}
        for l in logs:
            if _template(f"{l['name']}|{l['text']}") in spam and not _important(l["level"], l["text"]):
                continue
            try:
                _parse_one(l)
            except Exception:
                corrupt["/log (unparsed lines)"] += 1

    def _parse_one(l):
        t, text = l["t"], l["text"]
        lvl = l["level"] if isinstance(l["level"], int) else int(num(l["level"], 2))
        if lvl >= 4 or (ANOMALY_PAT.search(text) and not ANOMALY_IGNORE.search(text)):
            anomalies.append({"t": t, "level": ROS_LEVEL.get(lvl, str(lvl)), "source": l["name"], "text": text})
        if m := RX["step"].search(text):
            steps.append({"t": t, "method": m["meth"], "step": int(m["step"]), "desc": m["desc"].strip()})
            if PLANNED_STEP.search(m["desc"]):
                planned_markers.append((t, f"{m['meth']} step {m['step']}: {m['desc'].strip()}"))
            last_m = methods[-1] if methods else None
            same = last_m and last_m["name"] == m["meth"] and (not last_m["end"] or (t - last_m["end"]) < 2e9)
            if not same:
                lb = state["last_begin"]
                methods.append({"name": m["meth"], "start": t, "end": None, "nodes": [], "first_step": int(m["step"]),
                                "begin_seen": lb is not None and (t - lb) < 2e9})
            return
        if RX["meth_begin"].search(text):
            state["last_begin"] = t
            positions.append({"t": t, "what": "method begin, location node", "node": RX["meth_begin"].search(text)["b"]})
        if m := RX["meth_end"].search(text):
            if m["meth"]:
                for me in reversed(methods):
                    if me["name"] == m["meth"] and not me["end"]:
                        me["end"] = t
                        break
                planned_markers.append((t, f"end of method {m['meth']}"))
            elif m["node"]:
                positions.append({"t": t, "what": "load handled at location node", "node": m["node"]})
                if methods:
                    methods[-1]["nodes"].append(m["node"])
        if m := RX["lift_req"].search(text):
            lift_ev.append({"t": t, "ev": "move requested", "target": float(m["tgt"]), "actual": float(m["act"])})
        elif m := RX["lift_chk"].search(text):
            lift_ev.append({"t": t, "ev": f"position check {m['res'].lower()}", "actual": num(m["act"]),
                            "setpoint": num(m["sp"]), "detail": text})
        elif m := RX["lift_cmd"].search(text):
            if m["cmd"] in ("PickUp", "PutDown") and m["step"] == "Move":
                lift_ev.append({"t": t, "ev": f"{m['cmd']} lift started", "actual": float(m["h"])})
        if m := RX["reach_cmd"].search(text):
            reach_ev.append({"t": t, "cmd": m["cmd"], "step": m["step"]})
        if m := RX["traject_break"].search(text):
            positions.append({"t": t, "what": f"trajectory break (target reached), act vel {m['v']} mm/s"})
            planned_markers.append((t, "trajectory break (target reached)"))
        if m := RX["event_stop"].search(text):
            positions.append({"t": t, "what": "event stop setpoint", "x": int(m["x"]), "y": int(m["y"]), "phi": float(m["phi"])})
        if m := RX["virt_load"].search(text):
            positions.append({"t": t, "what": "virtual load position", "x": int(m["x"]), "y": int(m["y"])})
        if m := RX["loc_pos"].search(text):
            positions.append({"t": t, "what": "location position", "x": int(m["x"]), "y": int(m["y"])})
        if m := RX["agv_pos"].search(text):
            positions.append({"t": t, "what": "AGV position at drop", "x": int(m["x"]), "y": int(m["y"])})
        if m := RX["load_type"].search(text):
            load_ev.append({"t": t, "ev": f"load type set to {m['t']}"})
        if m := RX["load_sensor"].search(text):
            load_ev.append({"t": t, "ev": f"load sensor {m['n']}: load {m['s'].lower()}"})
        if m := RX["forks_free"].search(text):
            state["forks_flips"] += 1
            load_ev.append({"t": t, "ev": f"forks-free sensor {m['n']}: {m['s'].lower()}"})
        if "due to magic value" in text:
            load_ev.append({"t": t, "ev": "forks-free sensor returned a sentinel ('magic') value, replaced by 0"})
        if m := RX["ladarpos"].search(text):
            loc_corr.append({"t": t, "updates": int(m["n"]), "quality": int(m["q"]), "lat": int(m["lat"]),
                             "trans": int(m["tr"]), "phi": float(m["phi"])})
        if m := RX["scan_start"].search(text):
            state["cur_scan"] = {"t": t, "name": m["name"].strip(), "results": {}}
            scans.append(state["cur_scan"])
        cur = state["cur_scan"]
        if (m := RX["scan_result"].search(text)) and cur is not None:
            cur["results"][m["k"].strip()] = m["v"].strip()
        if "PPS CP2_LSL Result" in text and cur is not None:
            cur["results"].setdefault("pallet", []).append(text.split("Result :", 1)[-1].strip())
    guarded(facts, "parse application log", parse_logs)
    if methods:
        last_step_t = max(s["t"] for s in steps if s["method"] == methods[-1]["name"])
        if not methods[-1]["end"]:
            methods[-1]["running_at_end"] = True
            methods[-1]["last_step_t"] = last_step_t
        if not methods[0].get("begin_seen") and methods[0].get("first_step", 0) > 10:
            methods[0]["running_at_start"] = True
    facts.update({"methods": methods, "method_steps": steps, "positions": positions, "load_events": load_ev,
                  "scans": scans, "log_anomalies": anomalies, "lift_events": lift_ev, "reach_events": reach_ev})

    # ---------------- 5. sampled signals (0.1 s grid; fine for drives and axis moves)
    names = {k: _find(series, v) for k, v in SIG.items()}
    facts["signals_used"] = {k: n for k, (n, s) in names.items() if n}
    missing = [k for k, (n, s) in names.items() if not n]
    if missing:
        facts["data_quality"].append("signals not found (profile names may not match this vehicle): " + ", ".join(missing))
    S = {k: s for k, (n, s) in names.items() if s is not None}
    step_ns = int(0.1e9)
    grid = list(range(t0, t1 + 1, step_ns)) if t1 > t0 else [t0]
    sample = {k: [s.at(t) for t in grid] for k, s in S.items()}
    rel = [clk.rel(t) for t in grid]

    def motion():
        out = []
        if "speed" not in sample:
            return out
        mv = th["moving_mm_s"]
        runs = _segments(rel, sample["speed"], lambda v: v >= mv, 1.0, 0.5) + _segments(rel, sample["speed"], lambda v: v <= -mv, 1.0, 0.5)
        for a, b in sorted(runs):
            vs = [v for v in sample["speed"][a:b + 1] if v is not None]
            dist = sum(abs(v) * 0.1 for v in vs)
            if dist < 30:
                continue
            neg = sum(vs) < 0
            conv = profile.get("conventions", {})
            seg = {"start": grid[a], "end": grid[b], "duration_s": round(rel[b] - rel[a], 1),
                   "direction": f"{'negative' if neg else 'positive'} speed ({conv.get('negative_speed' if neg else 'positive_speed', '')})",
                   "peak_mm_s": round(max(abs(v) for v in vs)), "distance_mm": round(dist)}
            if "x" in sample and "y" in sample and sample["x"][a] is not None and sample["x"][b] is not None:
                seg["from_xy"] = (round(sample["x"][a]), round(sample["y"][a]))
                seg["to_xy"] = (round(sample["x"][b]), round(sample["y"][b]))
                if "phi" in sample and sample["phi"][b] is not None:
                    seg["heading_deg"] = round(sample["phi"][b], 1)
            if "field" in sample:
                seg["safety_fields"] = sorted({int(v) for v in sample["field"][a:b + 1] if v is not None})
            out.append(seg)
        return out
    facts["motion_segments"] = guarded(facts, "motion segments", motion, [])

    def axis_moves(key, thresh_rate=8.0, min_net=15.0):
        out = []
        if key not in sample:
            return out
        v = sample[key]
        d = [None] + [None if (v[i] is None or v[i - 1] is None) else abs(v[i] - v[i - 1]) / 0.1 for i in range(1, len(v))]
        for a, b in _segments(rel, d, lambda x: x >= thresh_rate, 0.8, 0.3):
            a = max(a - 1, 0)
            if v[a] is None or v[b] is None or abs(v[b] - v[a]) < min_net:
                continue
            out.append({"start": grid[a], "end": grid[b], "from": round(v[a], 1), "to": round(v[b], 1),
                        "duration_s": round(rel[b] - rel[a], 1)})
        return out
    facts["lift_moves"] = guarded(facts, "lift moves", lambda: axis_moves("lift"), [])
    facts["reach_moves"] = guarded(facts, "reach moves", lambda: axis_moves("reach"), [])

    # ---------------- 6. safety from /x90
    def safety():
        fc, me, al, ot = [], [], [], []
        for e in x90:
            if m := X90["field"].search(e["text"]):
                fc.append({"t": e["t"], "field": int(m["f"]), "vx": int(m["vx"]), "vy": int(m["vy"])})
            elif m := X90["mute"].search(e["text"]):
                me.append({"t": e["t"], "zone": m["zone"].strip(), "state": m["state"], "source": e["name"]})
            elif X90_ALARM.search(e["text"]) or (num(e["level"], 2) or 2) >= 4:
                al.append({"t": e["t"], "source": e["name"], "text": e["text"]})
            else:
                ot.append({"t": e["t"], "source": e["name"], "text": e["text"]})
        return {"field_changes": fc, "mute_events": me, "alarms": al, "other": ot}
    facts["safety"] = guarded(facts, "safety events", safety, {"field_changes": [], "mute_events": [], "alarms": [], "other": []})

    # ---------------- 7. boolean I/O: faults, E-stop, watchdogs, transitions, stop triggers
    flags, io_transitions, triggers = [], [], []
    trig_rx = re.compile(profile["safety_triggers"]["signal_regex"])
    field_rx = re.compile(profile["safety_triggers"].get("field_regex", r"$^"))
    brake_rx = re.compile(profile["safety_triggers"]["brake_regex"])

    def io():
        estop_ok = SIG.get("estop_ok", [""])[0]
        for k, s in series.items():
            if not s.v or not set(s.v) <= {0.0, 1.0}:
                continue
            if WATCHDOG_PAT.search(k):
                if len(s.v) < 10:
                    continue
                gaps = [(s.t[i] - s.t[i - 1]) / 1e9 for i in range(1, len(s.t))] + [(t1 - s.t[-1]) / 1e9]
                if max(gaps) > 0.5:
                    i = gaps.index(max(gaps))
                    flags.append({"severity": "high", "what": f"{k} stopped toggling for {max(gaps):.2f} s from {clk.wall(s.t[i])} (watchdog stall)"})
                continue
            for i in range(1, len(s.v)):
                kind = "brake" if brake_rx.search(k) else "field" if field_rx.search(k) else "safety" if trig_rx.search(k) else None
                if kind:
                    triggers.append({"t": s.t[i], "kind": kind, "text": f"{k} {int(s.v[i - 1])}→{int(s.v[i])}"})
            ones = [(s.t[i], s.t[i + 1] if i + 1 < len(s.t) else t1) for i, v in enumerate(s.v) if v == 1.0]
            if k == estop_ok:
                zeros = [s.t[i] for i, v in enumerate(s.v) if v == 0.0]
                if zeros:
                    flags.append({"severity": "high", "what": f"{k} dropped to 0 (E-stop chain open) {len(zeros)}× at " + ", ".join(clk.wall(z) for z in zeros[:5]) + (" …" if len(zeros) > 5 else "")})
                continue
            if FAULT_PAT.search(k) and ones and not re.search(r"ESTOP_OK|HardStopTst", k):
                span = "for the whole recording" if len(s.v) == 1 else f"{len(ones)}× at " + ", ".join(
                    f"{clk.wall(a, False)}–{clk.wall(b, False)}" for a, b in ones[:6]) + (" …" if len(ones) > 6 else "")
                flags.append({"severity": "medium" if re.search(r"Warn", k, re.I) else "high", "what": f"{k} = 1 {span}"})
            if 1 < len(s.v) <= 60:
                io_transitions.append({"key": k, "changes": [(t, int(v)) for t, v in zip(s.t, s.v)]})
            elif len(s.v) > 60:
                io_transitions.append({"key": k, "changes": f"{len(s.v) - 1} toggles (high-frequency)"})
    guarded(facts, "digital I/O", io)
    facts["io_transitions"] = io_transitions

    for le in lift_ev:
        if le["ev"] == "position check failed":
            flags.append({"severity": "low", "what": f"lift position check failed at {clk.wall(le['t'])}: {le['detail']}"})
    if state["forks_flips"] >= 3:
        flags.append({"severity": "low", "what": f"forks-free sensor changed state {state['forks_flips']} times (check for flicker / sentinel values)"})
    for a in facts["safety"]["alarms"]:
        flags.append({"severity": "high", "what": f"KAB-SAFE alarm at {clk.wall(a['t'])}: {a['text']}"})
        triggers.append({"t": a["t"], "kind": "safety", "text": f"KAB-SAFE: {a['text']}"})
    for a in anomalies:
        if a["level"] in ("WARN", "ERROR", "FATAL"):
            flags.append({"severity": "high" if a["level"] != "WARN" else "medium",
                          "what": f"{a['level']} log at {clk.wall(a['t'])} [{a['source']}]: {a['text']}"})
        if a["level"] in ("ERROR", "FATAL"):
            triggers.append({"t": a["t"], "kind": "error", "text": f"{a['level']} [{a['source']}] {a['text'][:120]}"})
    if "estop_pushed" in S and 1.0 in S["estop_pushed"].v:
        times = [clk.wall(t) for t, v in zip(S["estop_pushed"].t, S["estop_pushed"].v) if v == 1.0]
        flags.append({"severity": "high", "what": f"emergency stop button pressed {len(times)}× at {', '.join(times[:5])}" + (" …" if len(times) > 5 else "")})

    # ---------------- 8. stops on raw speed samples
    def stop_analysis():
        if "speed" not in S:
            return [], None
        sp_name = facts["signals_used"]["speed"]
        sp = full[sp_name] if sp_name in full and full[sp_name].t else S["speed"]
        pm = list(planned_markers)
        for i in range(1, len(sp.v)):
            if abs(sp.v[i]) <= th["standstill_mm_s"] < abs(sp.v[i - 1]):
                if "todo" in S:
                    left = S["todo"].at(sp.t[i])
                    if left is not None and abs(left) <= th.get("planned_todo_mm", 60):
                        pm.append((sp.t[i], f"trajectory complete (distance to do {left:.0f} mm)"))
                if "dist_to_stop" in S:
                    left = S["dist_to_stop"].at(sp.t[i])
                    if left is not None and abs(left) <= th.get("planned_dist_to_stop_mm", 60):
                        pm.append((sp.t[i], f"path planner stop point reached (distance to stop {left:.0f} mm)"))
        stops, res = find_stops(sp.t, sp.v, th, triggers, pm)
        cmd_name = facts["signals_used"].get("cmd_speed")
        cmd = full[cmd_name] if cmd_name in full and full[cmd_name].t else S.get("cmd_speed")
        if cmd is not None:
            for st in stops:
                if not st.get("t_brake"):
                    continue
                classify_commanded(st, cmd.at, sp.at, th)
        return stops, res
    stops, res = guarded(facts, "stop analysis", stop_analysis, ([], None))
    facts["stops"] = stops
    facts["speed_resolution_ms"] = res
    for st in stops:
        if st["class"] in ("safety stop", "safety stop (protective field)", "unexplained", "imposed (commanded speed still high)"):
            sev = "high" if st["class"] != "unexplained" else "medium"
            flags.append({"severity": sev, "what": f"{st['class']} at {clk.wall(st['t_standstill'])} from {st['speed_mm_s']} mm/s: "
                                                   f"{st['distance_mm']} mm in {st['braking_s']} s"
                                                   + (f", first trigger {st['first_trigger']}" if st.get("first_trigger") else "")})
    if res and res > 20:
        facts["data_quality"].append(f"speed signal updates only every ~{res} ms: stop timings are ±{res} ms")

    # ---------------- 9. health
    def health():
        h = {}
        for k in ("battery", "loc_quality", "loc_beacons"):
            if k in S and S[k].v:
                h[k] = {"min": min(S[k].v), "max": max(S[k].v), "first": S[k].v[0], "last": S[k].v[-1]}
        temps = {k: {"min": min(s.v), "max": max(s.v)} for k, s in series.items() if TEMP_PAT.search(k) and s.v}
        if temps:
            h["temperatures_C"] = temps
        if loc_corr:
            h["localisation_corrections"] = {"count": len(loc_corr), "min_quality_pct": min(c["quality"] for c in loc_corr),
                                             "max_abs_lat_mm": max(abs(c["lat"]) for c in loc_corr),
                                             "max_abs_trans_mm": max(abs(c["trans"]) for c in loc_corr),
                                             "max_abs_phi_deg": max(abs(c["phi"]) for c in loc_corr)}
        if wifi:
            rssi = [x for x in (num(v) for _, k, v in wifi if k == "rssi") if x is not None]
            bad = sum(1 for _, k, v in wifi if k == "rssi" and num(v) is None)
            link = [x for x in (num(v) for _, k, v in wifi if k == "linkspeed") if x is not None]
            bssids = sorted({str(v) for _, k, v in wifi if k == "bssid" and v})
            states = Counter(str(v) for _, k, v in wifi if k == "state" and v)
            h["wifi"] = {"rssi_dbm_min": min(rssi) if rssi else None, "rssi_dbm_max": max(rssi) if rssi else None,
                         "linkspeed_mbps_min": min(link) if link else None, "access_points": bssids, "states": dict(states)}
            if bad:
                facts["data_quality"].append(f"Wi-Fi: {bad} unreadable RSSI values skipped")
            if len(bssids) > 1:
                roams = []
                prev = None
                for t, k, v in wifi:
                    if k == "bssid" and v and v != prev:
                        if prev is not None:
                            roams.append(clk.wall(t, False))
                        prev = v
                flags.append({"severity": "low", "what": f"Wi-Fi roamed between {len(bssids)} access points, {len(roams)}× at {', '.join(roams[:5])}" + (" …" if len(roams) > 5 else "")})
            if any(s != "COMPLETED" for s in states):
                flags.append({"severity": "medium", "what": f"Wi-Fi state not always COMPLETED: {dict(states)}"})
            if rssi and min(rssi) < -70:
                flags.append({"severity": "medium", "what": f"weak Wi-Fi signal, down to {min(rssi):.0f} dBm"})
        if "loc_quality" in h and h["loc_quality"]["min"] < 70:
            flags.append({"severity": "medium", "what": f"localisation quality dropped to {h['loc_quality']['min']:.0f}%"})
        if "battery" in h and h["battery"]["min"] < 25:
            flags.append({"severity": "medium", "what": f"battery low: {h['battery']['min']:.0f}%"})
        h["laser_scan_topics"] = dict(scan_topics)
        empty = [c["topic"] for c in inv["channels"] if c["count"] == 0]
        if empty:
            h["empty_topics"] = empty
        return h
    facts["health"] = guarded(facts, "health", health, {})

    order = {"high": 0, "medium": 1, "low": 2}
    facts["flags"] = sorted(flags, key=lambda f: order[f["severity"]])

    # ---------------- 10. 1 Hz timeline
    def timeline():
        cols = [c for c in ("speed", "x", "y", "phi", "lift", "reach", "steer", "field", "todo") if c in sample]
        with open(os.path.join(out_dir, "timeline.csv"), "w", newline="") as tf:
            w = csv.writer(tf)
            w.writerow(["t_rel_s", "wall"] + cols)
            for i in range(0, len(grid), 10):
                w.writerow([f"{rel[i]:.1f}", clk.wall(grid[i], False)] +
                           [("" if sample[c][i] is None else f"{sample[c][i]:.1f}") for c in cols])
        return cols
    facts["timeline_columns"] = guarded(facts, "timeline", timeline, [])
    facts["_clock"] = clk
    return facts
