"""Extractor for ROS 1, ROS 2, protobuf (Foxglove) and generic JSON MCAPs.

No vendor knowledge: it recognises standard message types by schema name or by structure and
falls back to flattening every small message into numeric/boolean change series.
Messages are streamed (constant memory) and every section is isolated (mcap_common.guarded).

Artefacts:
  events.log      log messages; each line starts with +seconds and wall time
  changes.csv     value changes of every scalar leaf in small messages
  timeline.csv    one row per second: speed, x, y, yaw (when odometry/pose/tf is present)
  topic_gaps.csv  per-topic rate and largest gap
"""
from __future__ import annotations

import csv
import math
import os
import re
from bisect import bisect_right
from collections import Counter, defaultdict
from statistics import median

from mcap_common import Clock, decode_quality, guarded, iter_dicts
from stops import classify_commanded, find_stops

HEAVY = re.compile(r"PointCloud|Image|LaserScan|OccupancyGrid|Marker|SceneUpdate|Mesh|Grid|CameraInfo|Costmap|Map\b", re.I)
LOG_SCHEMA = re.compile(r"rosgraph_msgs/Log|rcl_interfaces/msg/Log|foxglove\.Log|\bLog$", re.I)
TWIST = re.compile(r"geometry_msgs/(msg/)?Twist(Stamped)?$", re.I)
TF = re.compile(r"tf2_msgs/(msg/)?TFMessage|foxglove\.FrameTransforms?", re.I)
BATTERY = re.compile(r"BatteryState", re.I)
JOINTS = re.compile(r"JointState", re.I)
DIAG = re.compile(r"DiagnosticArray", re.I)
AXIS_NAME = {"lift": re.compile(r"lift|mast|fork_?height|elevat", re.I), "reach": re.compile(r"reach|pantograph|telescop", re.I)}
BASE_FRAMES = {"base_link", "base_footprint", "agv", "base"}
MAX_LEAVES = 200


def _norm_level(schema: str | None, lvl) -> str:
    if isinstance(lvl, str) and not lvl.lstrip("-").isdigit():
        u = lvl.upper()
        return {"WARNING": "WARN", "ERR": "ERROR", "CRITICAL": "FATAL"}.get(u, u)
    try:
        lvl = int(lvl)
    except Exception:
        return str(lvl)
    s = schema or ""
    if "rcl_interfaces" in s:
        return {10: "DEBUG", 20: "INFO", 30: "WARN", 40: "ERROR", 50: "FATAL"}.get(lvl, str(lvl))
    if "foxglove" in s.lower():
        return {1: "DEBUG", 2: "INFO", 3: "WARN", 4: "ERROR", 5: "FATAL"}.get(lvl, str(lvl))
    return {1: "DEBUG", 2: "INFO", 4: "WARN", 8: "ERROR", 16: "FATAL"}.get(lvl, str(lvl))


def _leaves(d, prefix="", out=None):
    if out is None:
        out = []
    if len(out) > MAX_LEAVES:
        return out
    if isinstance(d, dict):
        for k, v in d.items():
            _leaves(v, f"{prefix}.{k}" if prefix else k, out)
    elif isinstance(d, list):
        if len(d) <= 16:
            for i, v in enumerate(d):
                _leaves(v, f"{prefix}[{i}]", out)
    elif isinstance(d, bool):
        out.append((prefix, 1.0 if d else 0.0))
    elif isinstance(d, (int, float)) and not (isinstance(d, float) and (math.isnan(d) or math.isinf(d))):
        out.append((prefix, float(d)))
    return out


def _yaw(q: dict) -> float | None:
    try:
        x, y, z, w = (float(q.get(k, 0) or 0) for k in ("x", "y", "z", "w"))
        if x == y == z == w == 0:
            return None
        return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    except Exception:
        return None


def _get(d, *path):
    for p in path:
        if not isinstance(d, dict):
            return None
        d = d.get(p)
    return d


class Seq:
    """Time-ordered samples with optional rate cap (keeps memory bounded on long recordings)."""

    def __init__(self, cap_hz: float | None = None):
        self.t: list[int] = []
        self.v: list = []
        self.min_dt = int(1e9 / cap_hz) if cap_hz else 0

    def add(self, t, v):
        if self.t and t - self.t[-1] < self.min_dt:
            return
        self.t.append(t)
        self.v.append(v)

    def at(self, t):
        i = bisect_right(self.t, t) - 1
        return self.v[i] if i >= 0 else None


def extract(path: str, inv: dict, out_dir: str, tz: str | None, profile: dict) -> dict:
    clk = Clock(inv["start_ns"], tz)
    t0, t1 = inv["start_ns"], inv["end_ns"]
    th = profile["thresholds"]
    cap = th.get("sample_rate_cap_hz", 100)
    facts = {"format": inv["format"], "tz": clk.tz_name, "profile": profile.get("name"),
             "conventions": profile.get("conventions", {}),
             "recording": {"start": clk.iso(t0), "end": clk.iso(t1), "duration_s": inv["duration_s"]},
             "data_quality": list(inv.get("warnings", []))}
    if clk.warning:
        facts["data_quality"].append(clk.warning)
    facts["system_info"] = [f"{m['name']}: {m['metadata']}" for m in inv.get("metadata", [])]

    heavy = {c["topic"] for c in inv["channels"] if c["schema_name"] and HEAVY.search(c["schema_name"])}
    arrivals: dict[str, list[int]] = defaultdict(list)
    logs, battery = [], []
    pose, speed_meas, speed_cmd = Seq(min(cap, 20)), Seq(cap), Seq(cap)  # pose at 20 Hz is plenty; speed at full rate for stop timing
    diag_last, diag_changes = {}, []
    joints: dict[str, Seq] = defaultdict(lambda: Seq(cap))
    last: dict = {}
    series: dict[str, list] = defaultdict(list)
    stats: dict = {}
    parse_errors = Counter()

    def read():
        with open(os.path.join(out_dir, "changes.csv"), "w", newline="") as cf:
            cw = csv.writer(cf)
            cw.writerow(["t_rel_s", "wall", "topic", "key", "value"])
            for topic, schema, t, d in iter_dicts(path, stats=stats, skip_topics=heavy):
                a = arrivals[topic]
                if len(a) < 200000:
                    a.append(t)
                try:
                    _one(cw, topic, schema or "", t, d)
                except Exception:
                    parse_errors[topic] += 1
        for tp in heavy:
            n = next((c["count"] for c in inv["channels"] if c["topic"] == tp), 0)
            arrivals.setdefault(tp, [])
            stats["skipped"][tp] = n

    def _one(cw, topic, s, t, d):
        if LOG_SCHEMA.search(s) or (("level" in d) and ("msg" in d or "message" in d) and len(d) < 12):
            logs.append({"t": t, "level": _norm_level(s, d.get("level")), "name": d.get("name", topic),
                         "text": str(d.get("msg", d.get("message", ""))).strip()})
            return
        if DIAG.search(s):
            for st in d.get("status", []) or []:
                key = f"{st.get('hardware_id', '')}/{st.get('name', '')}"
                lv = st.get("level")
                lv = lv[0] if isinstance(lv, list) and lv else lv
                if diag_last.get(key) != lv:
                    diag_last[key] = lv
                    diag_changes.append({"t": t, "key": key, "level": lv, "message": st.get("message", "")})
        pp = _get(d, "pose", "pose")
        p = pp if isinstance(pp, dict) and "position" in pp else _get(d, "pose")
        is_cmd = "cmd" in topic.lower()
        if isinstance(p, dict) and isinstance(p.get("position"), dict) and "x" in p["position"] and not is_cmd:
            pos = p["position"]
            pose.add(t, (float(pos["x"] or 0), float(pos.get("y", 0) or 0), _yaw(p.get("orientation") or {})))
        v_odom = _get(d, "twist", "twist", "linear", "x")
        if v_odom is not None and not is_cmd:
            speed_meas.add(t, float(v_odom) * 1000.0)
        if TWIST.search(s) or "cmd_vel" in topic:
            v = _get(d, "twist", "linear", "x") if "twist" in d else _get(d, "linear", "x")
            if v is not None:
                speed_cmd.add(t, float(v) * 1000.0)
        if TF.search(s) and not pose.t:
            for tr in d.get("transforms", []) or []:
                if tr.get("child_frame_id", "") in BASE_FRAMES:
                    tt = tr.get("transform", tr) or {}
                    tl = tt.get("translation", {}) or {}
                    if "x" in tl:
                        pose.add(t, (float(tl["x"]), float(tl.get("y", 0) or 0), _yaw(tt.get("rotation", {}) or {})))
        if BATTERY.search(s):
            pct = d.get("percentage")
            if pct is not None:
                battery.append(float(pct) * (100 if float(pct) <= 1.0 else 1))
        if JOINTS.search(s):
            for n, v in zip(d.get("name", []) or [], d.get("position", []) or []):
                joints[n].add(t, float(v))
        for k, v in _leaves(d):
            key = (topic, k)
            if last.get(key) != v:
                last[key] = v
                cw.writerow([f"{clk.rel(t):.3f}", clk.wall(t), topic, k, v])
                if len(series[f"{topic}:{k}"]) < 20000:
                    series[f"{topic}:{k}"].append((t, v))

    guarded(facts, "read recording", read)
    facts["data_quality"] += decode_quality(stats)
    facts["data_quality"] += [f"{tp}: {n} messages could not be interpreted" for tp, n in parse_errors.items()]

    # ---------------- units, pose jumps, speed
    scale = 1000.0
    jumps = []

    def units():
        nonlocal scale
        unit = profile.get("conventions", {}).get("pose_unit", "auto")
        if pose.t:
            mx = max(max(abs(x), abs(y)) for x, y, _ in pose.v)
            if unit == "mm" or (unit == "auto" and mx > 5000):
                scale = 1.0
                facts["units_note"] = f"pose values reach {mx:.0f}; treated as millimetres (would be {mx / 1000:.0f} km in metres)"
            else:
                facts["units_note"] = "pose treated as metres (ROS convention) and converted to mm"
    guarded(facts, "units", units)
    pose_mm = Seq()
    for t, (x, y, yaw) in zip(pose.t, pose.v):
        pose_mm.add(t, (x * scale, y * scale, yaw))

    def derive_speed():
        if speed_meas.t or len(pose_mm.t) < 3:
            if speed_meas.t:
                facts["speed_source"] = "odometry twist.linear.x (signed)"
            return
        maxv = th.get("max_plausible_speed_mm_s", 5000)
        for (ta, (xa, ya, _)), (tb, (xb, yb, _)) in zip(zip(pose_mm.t, pose_mm.v), zip(pose_mm.t[1:], pose_mm.v[1:])):
            if tb <= ta:
                continue
            sp = math.hypot(xb - xa, yb - ya) / ((tb - ta) / 1e9)
            if sp > maxv:
                jumps.append({"t": tb, "jump_mm": round(math.hypot(xb - xa, yb - ya))})
                speed_meas.add(tb, 0.0)
                continue
            speed_meas.add(tb, sp)
        facts["speed_source"] = "derived from pose (unsigned)"
    guarded(facts, "derive speed", derive_speed)
    if jumps:
        facts["localisation_jumps"] = jumps[:50]
        facts["data_quality"].append(f"{len(jumps)} position jumps faster than {th.get('max_plausible_speed_mm_s', 5000)} mm/s ignored "
                                     f"(localisation corrections), first at {clk.wall(jumps[0]['t'])}")

    grid = list(range(t0, t1 + 1, int(0.1e9))) if t1 > t0 else [t0]

    def motion():
        out = []
        if not speed_meas.t:
            return out
        sp = [speed_meas.at(t) for t in grid]
        mv = th["moving_mm_s"]
        for sign in (1, -1):
            run, runs = None, []
            for i, v in enumerate(sp):
                on = v is not None and v * sign >= mv
                if on and run is None:
                    run = [i, i]
                elif on:
                    run[1] = i
                elif run is not None and (i - run[1]) > 10:
                    runs.append(run)
                    run = None
            if run:
                runs.append(run)
            for a, b in runs:
                vs = [v for v in sp[a:b + 1] if v is not None]
                dist = sum(abs(v) * 0.1 for v in vs)
                if dist < 30 or (b - a) < 5:
                    continue
                conv = profile.get("conventions", {})
                seg = {"start": grid[a], "end": grid[b], "duration_s": round((b - a) * 0.1, 1),
                       "direction": f"{'negative' if sign < 0 else 'positive'} speed ({conv.get('negative_speed' if sign < 0 else 'positive_speed', '')})"
                       if facts.get("speed_source", "").endswith("(signed)") else "unsigned (from pose)",
                       "peak_mm_s": round(max(abs(v) for v in vs)), "distance_mm": round(dist)}
                pa, pb = pose_mm.at(grid[a]), pose_mm.at(grid[b])
                if pa and pb:
                    seg["from_xy"] = (round(pa[0]), round(pa[1]))
                    seg["to_xy"] = (round(pb[0]), round(pb[1]))
                    if pb[2] is not None:
                        seg["heading_deg"] = round(pb[2], 1)
                out.append(seg)
        return sorted(out, key=lambda s: s["start"])
    facts["motion_segments"] = guarded(facts, "motion segments", motion, [])

    def joint_moves(axis):
        out = []
        for n, seq in joints.items():
            if not AXIS_NAME[axis].search(n) or len(seq.t) < 2:
                continue
            start = None
            pts = list(zip(seq.t, seq.v))
            for (ta, va), (tb, vb) in zip(pts, pts[1:]):
                moving = abs(vb - va) > 0.002
                if moving and start is None:
                    start = (ta, va)
                if not moving and start is not None:
                    if abs(va - start[1]) > 0.015:
                        out.append({"joint": n, "start": start[0], "end": ta, "from": round(start[1] * 1000, 1),
                                    "to": round(va * 1000, 1), "duration_s": round((ta - start[0]) / 1e9, 1)})
                    start = None
        return out
    facts["lift_moves"] = guarded(facts, "lift moves", lambda: joint_moves("lift"), [])
    facts["reach_moves"] = guarded(facts, "reach moves", lambda: joint_moves("reach"), [])

    def write_logs():
        with open(os.path.join(out_dir, "events.log"), "w") as ef:
            for l in logs:
                ef.write(f"+{clk.rel(l['t']):09.3f} {clk.wall(l['t'])} {l['level']:5} [{l['name']}] {l['text']}\n")
    guarded(facts, "write logs", write_logs)
    facts["log_levels"] = dict(Counter(l["level"] for l in logs))
    facts["log_anomalies"] = [{"t": l["t"], "level": l["level"], "source": l["name"], "text": l["text"]}
                              for l in logs if l["level"] in ("WARN", "ERROR", "FATAL")]
    facts["diagnostics_changes"] = diag_changes

    flags, triggers = [], []
    trig_rx = re.compile(profile["safety_triggers"]["signal_regex"], re.I)
    field_rx = re.compile(profile["safety_triggers"].get("field_regex", r"$^"), re.I)
    brake_rx = re.compile(profile["safety_triggers"].get("brake_regex", r"$^"), re.I)

    def faults():
        for a in facts["log_anomalies"]:
            flags.append({"severity": "medium" if a["level"] == "WARN" else "high",
                          "what": f"{a['level']} log at {clk.wall(a['t'])} [{a['source']}]: {a['text'][:200]}"})
            if a["level"] in ("ERROR", "FATAL"):
                triggers.append({"t": a["t"], "kind": "error", "text": f"{a['level']} [{a['source']}] {a['text'][:120]}"})
        for dc in diag_changes:
            if dc["level"] not in (0, None):
                sev = {1: "medium", 2: "high", 3: "medium"}.get(dc["level"], "medium")
                name = {1: "WARN", 2: "ERROR", 3: "STALE"}.get(dc["level"], dc["level"])
                flags.append({"severity": sev, "what": f"diagnostic {dc['key']} -> {name} at {clk.wall(dc['t'])}: {dc['message']}"})
                if dc["level"] == 2:
                    triggers.append({"t": dc["t"], "kind": "error", "text": f"diagnostic {dc['key']} ERROR: {dc['message']}"})
        for k, seq in series.items():
            vals = {v for _, v in seq}
            if not vals <= {0.0, 1.0}:
                continue
            kind = "brake" if brake_rx.search(k) else "field" if field_rx.search(k) else "safety" if trig_rx.search(k) else None
            if not kind:
                continue
            for (ta, va), (tb, vb) in zip(seq, seq[1:]):
                triggers.append({"t": tb, "kind": kind, "text": f"{k} {int(va)}→{int(vb)}"})
            if kind == "safety" and 1.0 in vals:
                times = [clk.wall(t, False) for t, v in seq if v == 1.0][:5]
                flags.append({"severity": "high", "what": f"{k} became true at {', '.join(times)}"})
    guarded(facts, "faults", faults)

    def gaps():
        found = []
        with open(os.path.join(out_dir, "topic_gaps.csv"), "w", newline="") as gf:
            w = csv.writer(gf)
            w.writerow(["topic", "count", "median_period_s", "max_gap_s", "max_gap_at"])
            for tp, ts in sorted(arrivals.items()):
                if len(ts) < 5:
                    continue
                dts = [(b - a) / 1e9 for a, b in zip(ts, ts[1:])]
                med, mx = median(dts), max(dts)
                at_t = ts[dts.index(mx)]
                w.writerow([tp, len(ts), f"{med:.4f}", f"{mx:.3f}", clk.wall(at_t)])
                if med > 0 and mx > max(5 * med, 1.0):
                    found.append({"topic": tp, "gap_s": round(mx, 2), "at": at_t})
                    flags.append({"severity": "medium", "what": f"{tp}: no messages for {mx:.2f} s from {clk.wall(at_t)} (normal period {med:.3f} s)"})
        return found
    facts["topic_gaps"] = guarded(facts, "topic gaps", gaps, [])

    def stop_analysis():
        if not speed_meas.t:
            return [], None
        stops, res = find_stops(speed_meas.t, speed_meas.v, th, triggers, [])
        if speed_cmd.t:
            for st in stops:
                if st.get("t_brake"):
                    classify_commanded(st, speed_cmd.at, speed_meas.at, th)
        for st in stops:  # generic recordings rarely say why a stop was intended: be honest about it
            if st["class"] == "unexplained":
                st["class"] = "stopped (no cause recorded)"
        return stops, res
    stops, res = guarded(facts, "stop analysis", stop_analysis, ([], None))
    facts["stops"], facts["speed_resolution_ms"] = stops, res
    for st in stops:
        if st["class"] in ("safety stop", "safety stop (protective field)", "imposed (commanded speed still high)"):
            flags.append({"severity": "high", "what": f"{st['class']} at {clk.wall(st['t_standstill'])} from {st['speed_mm_s']} mm/s: "
                                                      f"{st['distance_mm']} mm in {st['braking_s']} s"
                                                      + (f", first trigger {st['first_trigger']}" if st.get("first_trigger") else "")})
    if res and res > 50:
        facts["data_quality"].append(f"speed updates only every ~{res} ms: stop timings are ±{res} ms")

    health = {}
    if battery:
        health["battery"] = {"min": min(battery), "max": max(battery), "first": battery[0], "last": battery[-1]}
        if min(battery) < 25:
            flags.append({"severity": "medium", "what": f"battery low: {min(battery):.0f}%"})
    if speed_cmd.t:
        health["commanded_speed_mm_s"] = {"min": round(min(speed_cmd.v)), "max": round(max(speed_cmd.v))}
    health["heavy_topics_counted_only"] = sorted(heavy)
    empty = [c["topic"] for c in inv["channels"] if c["count"] == 0]
    if empty:
        health["empty_topics"] = empty
    facts["health"] = health
    order = {"high": 0, "medium": 1, "low": 2}
    facts["flags"] = sorted(flags, key=lambda f: order[f["severity"]])

    def timeline():
        cols = ["speed", "x", "y", "yaw"]
        with open(os.path.join(out_dir, "timeline.csv"), "w", newline="") as tf:
            w = csv.writer(tf)
            w.writerow(["t_rel_s", "wall"] + cols)
            for i in range(0, len(grid), 10):
                t = grid[i]
                s = speed_meas.at(t)
                p = pose_mm.at(t)
                w.writerow([f"{clk.rel(t):.1f}", clk.wall(t, False), f"{s:.0f}" if s is not None else "",
                            f"{p[0]:.0f}" if p else "", f"{p[1]:.0f}" if p else "",
                            f"{p[2]:.1f}" if p and p[2] is not None else ""])
        return cols
    facts["timeline_columns"] = guarded(facts, "timeline", timeline, [])
    for k in ("methods", "method_steps", "positions", "load_events", "scans", "lift_events", "reach_events", "io_transitions"):
        facts.setdefault(k, [])
    facts["safety"] = {"field_changes": [], "mute_events": [], "alarms": [], "other": []}
    facts["_clock"] = clk
    return facts
