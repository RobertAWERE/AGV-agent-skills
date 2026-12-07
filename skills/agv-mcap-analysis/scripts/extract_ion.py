"""Extractor for the Ion Core "CSVtoMCAP" export (KAB-PC / KAB-SAFE AGVs).

Produces a facts dict (see analyse.py) plus artefacts in the output folder:
  events.log      application log (/log) with spam templates removed, one line per event
  safety.log      KAB-SAFE events (/x90)
  changes.csv     every value change on /DI /DO /NI /NO /diagnostics (t_rel, topic, key, value)
  timeline.csv    one row per second: speed, pose, lift, reach, steer, safety field, distance to do
  parameters.csv  /ensvar parameter snapshot (symbol, value, unit value, description)
"""
from __future__ import annotations

import csv
import json
import os
import re
from bisect import bisect_right
from collections import Counter, defaultdict

from mcap.reader import make_reader

from mcap_common import Clock

# ------------------------------------------------------------------ signal names

SIG = {
    "speed": ["NI_DriveSpeed"],
    "x": ["PosFus.Position.Position x [mm]"],
    "y": ["PosFus.Position.Position y [mm]"],
    "phi": ["PosFus.Position.Position phi [deg]"],
    "lift": ["Lift1.Position.Actual position [mm]", "NI_LiftEnc"],
    "reach": ["NI_ReachEnc"],
    "steer": ["NI_SteerAngle"],
    "field": ["NI_SAFE_FIELD_ID"],
    "todo": ["PathProc.Metrics.Distance to do [mm]"],
    "battery": ["NI_BATTERY_CORE", "NI_OBR3_Battery"],
    "loc_quality": ["LadarPosRD.Position.Quality [bool]"],
    "loc_beacons": ["LadarPosRD.Position.Used Beacons [bool]"],
    "loaded": ["DO_X90_Loaded"],
    "estop_ok": ["DI_SAF_ESTOP_OK"],
    "estop_pushed": ["DI_OBR1_EmerStopPshd"],
    "drive_brake": ["DO_OBR1_DriveBrake"],
}
TEMP_PAT = re.compile(r"Temp", re.I)
FAULT_PAT = re.compile(r"(ContamErr|ContamWarn|DeviceErr|ProcessError|EmerStopPshd|BRAKE_ERROR|_ERR\b|_ERR\s|Error|Fault|"
                       r"OVERFLOW|UNDERFLOW|SRDO_ERR|COLLISION|EmcyHigh|EmcyLow|REBOOT_TMO)", re.I)
WATCHDOG_PAT = re.compile(r"WATCHDOG|SAFETY_WD", re.I)
SKIP_TOPICS_HEAVY = {"/site", "/agv", "/tf"}  # map + footprint + 100 Hz transforms: not needed for narration

# ------------------------------------------------------------------ log patterns

RX = {
    "step": re.compile(r"Method executing Method : (?P<meth>\S+) , Step (?P<step>\d+): (?P<desc>.*)"),
    "meth_begin": re.compile(r"MethMngr:begin .*LocationNodeIdx=(?P<a>-?\d+), (?P<b>-?\d+)"),
    "meth_end": re.compile(r"Set end of method (?:End of Method : (?P<meth>\S+)|MethMngr:end .*LocationNodeIdx=(?P<node>-?\d+))"),
    "lift_req": re.compile(r"Lift (?P<n>\d+): Movement Start Requested\. Target: (?P<tgt>-?[\d.]+) mm \(Act: (?P<act>-?[\d.]+)\)"),
    "lift_chk": re.compile(r"Lift (?P<n>\d+): Position Check (?P<res>Success|Failed)(?:.*?Act: (?P<act>-?[\d.]+), Sp: (?P<sp>-?[\d.]+))?(?P<rest>.*)"),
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
X90 = {
    "field": re.compile(r"Safety field has changed to\s+(?P<f>\d+)\.\s+Vx:\s+(?P<vx>-?\d+)\s+Vy:\s+(?P<vy>-?\d+)"),
    "mute": re.compile(r"^(?P<zone>.+?) (?P<state>no longer muted|no longer infringed|muted|unmuted|infringed)\.?$"),
}
X90_ALARM = re.compile(r"stop|violat|error|fault|fail|timeout|e-?stop|emergency|ss[012]|brake|discrepan", re.I)
ROS_LEVEL = {1: "DEBUG", 2: "INFO", 4: "WARN", 8: "ERROR", 16: "FATAL"}
SPAM_LIMIT = 150  # a template seen more than this many times is summarised, not listed


def _strip_msg(msg: str) -> tuple[str, str]:
    m = re.match(r"(MSG\d+)\s*:\s*(.*)$", msg or "")
    if not m:
        return "", msg or ""
    code, text = m.group(1), m.group(2)
    text = re.sub(r"^Application info\s*", "", text)
    return code, text.strip()


def _template(s: str) -> str:
    return re.sub(r"-?\d+(\.\d+)?", "N", s)


class Series:
    """Step-function time series built from change records."""

    def __init__(self):
        self.t: list[int] = []
        self.v: list[float] = []

    def add(self, t: int, v: float):
        if self.v and self.v[-1] == v:
            return
        self.t.append(t)
        self.v.append(v)

    def at(self, t: int):
        i = bisect_right(self.t, t) - 1
        return self.v[i] if i >= 0 else None

    def __len__(self):
        return len(self.v)


def _num(s):
    try:
        return float(s)
    except Exception:
        return None


def _find(series: dict, names: list[str]):
    for n in names:
        if n in series:
            return n, series[n]
    return None, None


def _segments(sample_t, sample_v, active, merge_gap, min_len):
    """Return [(i_start, i_end)] runs where active(v) holds, merging short gaps."""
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


# ------------------------------------------------------------------ main extractor

def extract(path: str, inv: dict, out_dir: str, tz: str | None) -> dict:
    clk = Clock(inv["start_ns"], tz)
    t0, t1 = inv["start_ns"], inv["end_ns"]
    topics_present = {c["topic"] for c in inv["channels"] if c["count"]}
    facts: dict = {"format": "ion-csvtomcap", "tz": clk.tz_name, "recording": {
        "start": clk.iso(t0), "end": clk.iso(t1), "duration_s": inv["duration_s"]}}

    series: dict[str, Series] = defaultdict(Series)
    raw_changes = open(os.path.join(out_dir, "changes.csv"), "w", newline="")
    cw = csv.writer(raw_changes)
    cw.writerow(["t_rel_s", "wall", "topic", "key", "value"])
    logs, x90, wifi = [], [], []
    system_info, params = [], []
    scan_topics = Counter()
    last_raw: dict = {}

    wanted = [t for t in topics_present if t not in SKIP_TOPICS_HEAVY]
    with open(path, "rb") as f:
        r = make_reader(f)
        from mcap_common import _safe_iter
        for sc, ch, msg in _safe_iter(r, wanted):
            tp = ch.topic
            if tp.startswith("/LDScanLog"):
                scan_topics[tp] += 1
                continue
            try:
                d = json.loads(msg.data)
            except Exception:
                continue
            t = msg.log_time
            if tp in ("/DI", "/DO", "/NI", "/NO", "/diagnostics"):
                for st in d.get("status", []):
                    for kv in st.get("values", []):
                        k = kv.get("key", "")
                        k = f"{st.get('hardware_id','')}.{st.get('name','')}.{k}" if tp == "/diagnostics" else k.split(" | ")[0]
                        v = kv.get("value")
                        if last_raw.get((tp, k)) != v:
                            last_raw[(tp, k)] = v
                            cw.writerow([f"{clk.rel(t):.3f}", clk.wall(t), tp, k, v])
                            fv = _num(v)
                            if fv is not None:
                                series[k].add(t, fv)
                    if tp == "/diagnostics" and st.get("level", 0) not in (0, None):
                        logs.append({"t": t, "level": 8, "name": f"diag:{st.get('hardware_id')}", "code": "",
                                     "text": f"{st.get('name')} level {st.get('level')}: {st.get('message')}"})
            elif tp in ("/log", "/appldia"):
                code, text = _strip_msg(d.get("msg", ""))
                logs.append({"t": t, "level": d.get("level"), "name": d.get("name"), "code": code, "text": text})
            elif tp == "/x90":
                x90.append({"t": t, "level": d.get("level"), "name": d.get("name"), "text": (d.get("msg") or "").strip()})
            elif tp == "/wifi_metrics":
                for s in d.get("status", []):
                    if s.get("message") is not None:
                        wifi.append((t, s.get("topic", "").split(".")[-1], s["message"][0] if s["message"] else None))
            elif tp == "/system_info" and not system_info:
                system_info = [(s.get("key"), s.get("value")) for s in d.get("status", [])]
            elif tp == "/ensvar" and not params:
                params = d.get("status", [])
    raw_changes.close()

    # ---------------- system info
    keep = re.compile(r"version|Build on|Configuration|Vehicle ID|Run Time|work hours|Core target|KAB-SAFE Id", re.I)
    sysinfo = []
    seen = set()
    for k, v in system_info:
        v = (v or "").strip()
        if v and keep.search(v) and v not in seen:
            seen.add(v)
            sysinfo.append(re.sub(r"\s{2,}", " ", v))
    facts["system_info"] = sysinfo
    if params:
        with open(os.path.join(out_dir, "parameters.csv"), "w", newline="") as pf:
            w = csv.writer(pf)
            w.writerow(["symbol", "internal_value", "unit_value", "description"])
            for p in params:
                w.writerow([p.get("symbol"), p.get("internalvalue"), p.get("unitvalue"), p.get("description")])
        facts["parameters_count"] = len(params)

    # ---------------- application log: spam suppression + events.log
    tmpl = Counter(_template(f"{l['name']}|{l['text']}") for l in logs)
    spam = {k for k, n in tmpl.items() if n > SPAM_LIMIT}
    facts["log_suppressed"] = [{"template": k.split("|", 1)[1], "source": k.split("|", 1)[0], "count": n}
                               for k, n in tmpl.most_common() if k in spam]
    levels = Counter(ROS_LEVEL.get(l["level"], str(l["level"])) for l in logs)
    facts["log_levels"] = dict(levels)
    with open(os.path.join(out_dir, "events.log"), "w") as ef:
        for l in logs:
            if _template(f"{l['name']}|{l['text']}") in spam:
                continue
            ef.write(f"{clk.wall(l['t'])} {ROS_LEVEL.get(l['level'], l['level']):5} [{l['name']}] {l['code']+' ' if l['code'] else ''}{l['text']}\n")
    with open(os.path.join(out_dir, "safety.log"), "w") as sf:
        for e in x90:
            sf.write(f"{clk.wall(e['t'])} [{e['name']}] {e['text']}\n")

    # ---------------- parse structured events from the log
    methods, steps, lift_ev, reach_ev, load_ev, scans, anomalies = [], [], [], [], [], [], []
    loc_corr, positions = [], []
    cur_scan = None
    last_begin = None
    forks_flips = 0
    for l in logs:
        t, text = l["t"], l["text"]
        if (l["level"] or 0) >= 4 or (ANOMALY_PAT.search(text) and not ANOMALY_IGNORE.search(text)):
            anomalies.append({"t": t, "level": ROS_LEVEL.get(l["level"], l["level"]), "source": l["name"], "text": text})
        if m := RX["step"].search(text):
            steps.append({"t": t, "method": m["meth"], "step": int(m["step"]), "desc": m["desc"].strip()})
            last_m = methods[-1] if methods else None
            same_running = last_m and last_m["name"] == m["meth"] and (
                not last_m["end"] or (t - last_m["end"]) < 2e9)  # trailing "End of method" step
            if not same_running:
                methods.append({"name": m["meth"], "start": t, "end": None, "nodes": [], "first_step": int(m["step"]),
                                "begin_seen": last_begin is not None and (t - last_begin) < 2e9})
            continue
        if m := RX["meth_begin"].search(text):
            last_begin = t
            positions.append({"t": t, "what": "method begin, location node", "node": m["b"]})
        if m := RX["meth_end"].search(text):
            if m["meth"]:
                for me in reversed(methods):
                    if me["name"] == m["meth"] and not me["end"]:
                        me["end"] = t
                        break
            elif m["node"]:
                positions.append({"t": t, "what": "load handled at location node", "node": m["node"]})
                if methods:
                    methods[-1]["nodes"].append(m["node"])
        if m := RX["lift_req"].search(text):
            lift_ev.append({"t": t, "ev": "move requested", "target": float(m["tgt"]), "actual": float(m["act"])})
        elif m := RX["lift_chk"].search(text):
            lift_ev.append({"t": t, "ev": f"position check {m['res'].lower()}", "actual": _num(m["act"]),
                            "setpoint": _num(m["sp"]), "detail": text})
        elif m := RX["lift_cmd"].search(text):
            if m["cmd"] in ("PickUp", "PutDown") and m["step"] == "Move":
                lift_ev.append({"t": t, "ev": f"{m['cmd']} lift started", "actual": float(m["h"])})
        if m := RX["reach_cmd"].search(text):
            reach_ev.append({"t": t, "cmd": m["cmd"], "step": m["step"]})
        if m := RX["traject_break"].search(text):
            positions.append({"t": t, "what": f"trajectory break (target reached / event stop), act vel {m['v']} mm/s"})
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
            forks_flips += 1
            load_ev.append({"t": t, "ev": f"forks-free sensor {m['n']}: {m['s'].lower()}"})
        if "due to magic value" in text:
            load_ev.append({"t": t, "ev": "forks-free sensor returned a sentinel ('magic') value, replaced by 0"})
        if m := RX["ladarpos"].search(text):
            loc_corr.append({"t": t, "updates": int(m["n"]), "quality": int(m["q"]), "lat": int(m["lat"]),
                             "trans": int(m["tr"]), "phi": float(m["phi"])})
        if m := RX["scan_start"].search(text):
            cur_scan = {"t": t, "name": m["name"].strip(), "results": {}}
            scans.append(cur_scan)
        if (m := RX["scan_result"].search(text)) and cur_scan is not None:
            cur_scan["results"][m["k"].strip()] = m["v"].strip()
        if "PPS CP2_LSL Result" in text and cur_scan is not None:
            cur_scan["results"].setdefault("pallet", []).append(text.split("Result :", 1)[-1].strip())

    # ---------------- sampled signals
    names = {k: _find(series, v) for k, v in SIG.items()}
    facts["signals_used"] = {k: n for k, (n, s) in names.items() if n}
    S = {k: s for k, (n, s) in names.items() if s is not None}
    step_ns = int(0.1e9)
    grid = list(range(t0, t1 + 1, step_ns))
    sample = {k: [s.at(t) for t in grid] for k, s in S.items()}
    rel = [clk.rel(t) for t in grid]

    # motion segments
    motion = []
    if "speed" in sample:
        runs = _segments(rel, sample["speed"], lambda v: v >= 15, 1.0, 0.5) + \
            _segments(rel, sample["speed"], lambda v: v <= -15, 1.0, 0.5)
        for a, b in sorted(runs):
            vs = [v for v in sample["speed"][a:b + 1] if v is not None]
            dist = sum(abs(v) * 0.1 for v in vs)
            if dist < 30:
                continue
            seg = {"start": grid[a], "end": grid[b], "duration_s": round(rel[b] - rel[a], 1),
                   "direction": "negative drive speed" if sum(vs) < 0 else "positive drive speed",
                   "peak_mm_s": round(max(abs(v) for v in vs)), "distance_mm": round(dist)}
            if "x" in sample and "y" in sample and sample["x"][a] is not None:
                seg["from_xy"] = (round(sample["x"][a]), round(sample["y"][a]))
                seg["to_xy"] = (round(sample["x"][b]), round(sample["y"][b]))
                seg["heading_deg"] = round(sample["phi"][b], 1) if "phi" in sample and sample["phi"][b] is not None else None
            if "field" in sample:
                seg["safety_fields"] = sorted({int(v) for v in sample["field"][a:b + 1] if v is not None})
            motion.append(seg)
    facts["motion_segments"] = motion

    def axis_moves(key, thresh_rate, min_net):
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

    facts["lift_moves"] = axis_moves("lift", 8.0, 15.0)
    facts["reach_moves"] = axis_moves("reach", 8.0, 15.0)
    facts["lift_events"] = lift_ev
    facts["reach_events"] = reach_ev
    facts["methods"] = methods
    facts["method_steps"] = steps
    facts["positions"] = positions
    facts["load_events"] = load_ev
    facts["scans"] = scans
    facts["log_anomalies"] = anomalies

    # ---------------- safety (KAB-SAFE /x90 + safety I/O)
    field_changes, mute_events, x90_alarms, x90_other = [], [], [], []
    for e in x90:
        if m := X90["field"].search(e["text"]):
            field_changes.append({"t": e["t"], "field": int(m["f"]), "vx": int(m["vx"]), "vy": int(m["vy"])})
        elif m := X90["mute"].search(e["text"]):
            mute_events.append({"t": e["t"], "zone": m["zone"].strip(), "state": m["state"], "source": e["name"]})
        elif X90_ALARM.search(e["text"]) or (e["level"] or 0) >= 4:
            x90_alarms.append({"t": e["t"], "source": e["name"], "text": e["text"]})
        else:
            x90_other.append({"t": e["t"], "source": e["name"], "text": e["text"]})
    facts["safety"] = {"field_changes": field_changes, "mute_events": mute_events,
                       "alarms": x90_alarms, "other": x90_other}

    # boolean I/O: faults, E-stop, watchdogs, transitions
    flags, io_transitions = [], []
    dur = inv["duration_s"]
    for k, s in series.items():
        if not set(s.v) <= {0.0, 1.0}:
            continue
        if WATCHDOG_PAT.search(k):
            if len(s.v) < 10:  # static signal, not a live toggling watchdog in this export
                continue
            gaps = [(s.t[i] - s.t[i - 1]) / 1e9 for i in range(1, len(s.t))]
            tail = (t1 - s.t[-1]) / 1e9 if s.t else dur
            worst = max(gaps + [tail]) if s.t else dur
            if worst > 0.5:
                flags.append({"severity": "high", "what": f"{k} stopped toggling for {worst:.2f} s (watchdog stall)"})
            continue
        ones = [(s.t[i], s.t[i + 1] if i + 1 < len(s.t) else t1) for i, v in enumerate(s.v) if v == 1.0]
        if k == SIG["estop_ok"][0]:
            zeros = [s.t[i] for i, v in enumerate(s.v) if v == 0.0]
            if zeros:
                flags.append({"severity": "high", "what": f"{k} dropped to 0 (E-stop chain open) at " + ", ".join(clk.wall(z) for z in zeros[:5])})
            continue
        if FAULT_PAT.search(k) and ones and not re.search(r"ESTOP_OK|HardStopTst", k):
            whole = len(s.v) == 1
            span = "for the whole recording" if whole else "at " + ", ".join(f"{clk.wall(a, False)}–{clk.wall(b, False)}" for a, b in ones[:6])
            sev = "medium" if re.search(r"Warn", k, re.I) else "high"
            flags.append({"severity": sev, "what": f"{k} = 1 {span}"})
        if 1 < len(s.v) <= 60:
            io_transitions.append({"key": k, "changes": [(t, int(v)) for t, v in zip(s.t, s.v)]})
        elif len(s.v) > 60:
            io_transitions.append({"key": k, "changes": f"{len(s.v)-1} toggles (high-frequency)"})
    facts["io_transitions"] = io_transitions

    for le in lift_ev:
        if le["ev"] == "position check failed":
            flags.append({"severity": "low", "what": f"lift position check failed at {clk.wall(le['t'])}: {le['detail']}"})
    if forks_flips >= 3:
        flags.append({"severity": "low", "what": f"forks-free sensor changed state {forks_flips} times (check for flicker / sentinel values)"})
    for a in x90_alarms:
        flags.append({"severity": "high", "what": f"KAB-SAFE alarm at {clk.wall(a['t'])}: {a['text']}"})
    for a in anomalies:
        if a["level"] in ("WARN", "ERROR", "FATAL"):
            flags.append({"severity": "high" if a["level"] != "WARN" else "medium",
                          "what": f"{a['level']} log at {clk.wall(a['t'])} [{a['source']}]: {a['text']}"})
    if "estop_pushed" in S and 1.0 in S["estop_pushed"].v:
        flags.append({"severity": "high", "what": "emergency stop button pressed during recording"})

    # ---------------- health
    health = {}
    def stats(key):
        if key in S and S[key].v:
            vs = [v for v in S[key].v]
            return {"min": min(vs), "max": max(vs), "first": vs[0], "last": vs[-1]}
    for k in ("battery", "loc_quality", "loc_beacons"):
        if st := stats(k):
            health[k] = st
    temps = {k: {"min": min(s.v), "max": max(s.v)} for k, s in series.items() if TEMP_PAT.search(k) and s.v}
    if temps:
        health["temperatures_C"] = temps
    if loc_corr:
        health["localisation_corrections"] = {"count": len(loc_corr), "min_quality_pct": min(c["quality"] for c in loc_corr),
                                              "max_abs_lat_mm": max(abs(c["lat"]) for c in loc_corr),
                                              "max_abs_trans_mm": max(abs(c["trans"]) for c in loc_corr),
                                              "max_abs_phi_deg": max(abs(c["phi"]) for c in loc_corr)}
    if wifi:
        rssi = [int(re.sub(r"[^\d-]", "", v)) for _, k, v in wifi if k == "rssi" and v]
        link = [int(re.sub(r"[^\d]", "", v)) for _, k, v in wifi if k == "linkspeed" and v]
        bssids = sorted({v for _, k, v in wifi if k == "bssid" and v})
        states = Counter(v for _, k, v in wifi if k == "state" and v)
        health["wifi"] = {"rssi_dbm_min": min(rssi) if rssi else None, "rssi_dbm_max": max(rssi) if rssi else None,
                          "linkspeed_mbps_min": min(link) if link else None, "access_points": bssids, "states": dict(states)}
        if len(bssids) > 1:
            flags.append({"severity": "low", "what": f"Wi-Fi roamed between {len(bssids)} access points"})
        if any(s != "COMPLETED" for s in states):
            flags.append({"severity": "medium", "what": f"Wi-Fi state not always COMPLETED: {dict(states)}"})
        if rssi and min(rssi) < -70:
            flags.append({"severity": "medium", "what": f"weak Wi-Fi signal, down to {min(rssi)} dBm"})
    if "loc_quality" in health and health["loc_quality"]["min"] < 70:
        flags.append({"severity": "medium", "what": f"localisation quality dropped to {health['loc_quality']['min']:.0f}%"})
    if "battery" in health and health["battery"]["min"] < 25:
        flags.append({"severity": "medium", "what": f"battery low: {health['battery']['min']:.0f}%"})
    health["laser_scan_topics"] = dict(scan_topics)
    empty = [c["topic"] for c in inv["channels"] if c["count"] == 0]
    if empty:
        health["empty_topics"] = empty
    facts["health"] = health
    order = {"high": 0, "medium": 1, "low": 2}
    facts["flags"] = sorted(flags, key=lambda f: order[f["severity"]])

    # ---------------- 1 Hz timeline
    cols = [c for c in ("speed", "x", "y", "phi", "lift", "reach", "steer", "field", "todo") if c in sample]
    with open(os.path.join(out_dir, "timeline.csv"), "w", newline="") as tf:
        w = csv.writer(tf)
        w.writerow(["t_rel_s", "wall"] + cols)
        for i in range(0, len(grid), 10):
            w.writerow([f"{rel[i]:.1f}", clk.wall(grid[i], False)] +
                       [("" if sample[c][i] is None else f"{sample[c][i]:.1f}") for c in cols])
    facts["timeline_columns"] = cols
    facts["_clock"] = clk
    return facts
