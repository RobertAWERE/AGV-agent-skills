"""Extractor for ROS 1, ROS 2, protobuf (Foxglove) and generic JSON MCAPs.

No vendor knowledge: it recognises standard message types by schema name and falls back to
flattening every small message into numeric/boolean change series.

Artefacts:
  events.log    log messages (rosgraph_msgs/Log, rcl_interfaces/msg/Log, foxglove.Log, JSON {level,msg})
  changes.csv   value changes of every scalar leaf in small messages
  timeline.csv  one row per second: speed, x, y, yaw (when odometry/pose/tf is present)
  topic_gaps.csv  per-topic rate and largest gap
"""
from __future__ import annotations

import csv
import math
import os
import re
from collections import Counter, defaultdict
from statistics import median

from mcap_common import Clock, iter_dicts

HEAVY = re.compile(r"PointCloud|Image|LaserScan|OccupancyGrid|Marker|SceneUpdate|Mesh|Grid|CameraInfo|Costmap|Map\b", re.I)
LOG_SCHEMA = re.compile(r"rosgraph_msgs/Log|rcl_interfaces/msg/Log|foxglove\.Log|\bLog$", re.I)
TWIST = re.compile(r"geometry_msgs/(msg/)?Twist(Stamped)?$", re.I)
TF = re.compile(r"tf2_msgs/(msg/)?TFMessage|foxglove\.FrameTransforms?", re.I)
BATTERY = re.compile(r"BatteryState", re.I)
JOINTS = re.compile(r"JointState", re.I)
DIAG = re.compile(r"DiagnosticArray", re.I)
FAULT_KEY = re.compile(r"e_?stop|emergency|fault|error|collision|protective_?stop|safety_?stop|bumper", re.I)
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
    elif isinstance(d, (int, float)) and not (isinstance(d, float) and math.isnan(d)):
        out.append((prefix, float(d)))
    return out


def _yaw(q: dict) -> float | None:
    try:
        x, y, z, w = (float(q.get(k, 0)) for k in ("x", "y", "z", "w"))
        return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    except Exception:
        return None


def _get(d, *path):
    for p in path:
        if not isinstance(d, dict):
            return None
        d = d.get(p)
    return d


def extract(path: str, inv: dict, out_dir: str, tz: str | None) -> dict:
    clk = Clock(inv["start_ns"], tz)
    t0, t1 = inv["start_ns"], inv["end_ns"]
    facts = {"format": inv["format"], "tz": clk.tz_name, "recording": {
        "start": clk.iso(t0), "end": clk.iso(t1), "duration_s": inv["duration_s"]}}
    facts["system_info"] = [f"{m['name']}: {m['metadata']}" for m in inv.get("metadata", [])]

    heavy_topics = {c["topic"] for c in inv["channels"] if c["schema_name"] and HEAVY.search(c["schema_name"])}
    arrivals: dict[str, list[int]] = defaultdict(list)
    logs, pose, speed_meas, speed_cmd, battery = [], [], [], [], []
    diag_last, diag_changes = {}, []
    joints: dict[str, list] = defaultdict(list)
    last: dict = {}
    series: dict[str, list] = defaultdict(list)

    cf = open(os.path.join(out_dir, "changes.csv"), "w", newline="")
    cw = csv.writer(cf)
    cw.writerow(["t_rel_s", "wall", "topic", "key", "value"])
    for topic, schema, t, d in iter_dicts(path):
        arrivals[topic].append(t)
        if topic in heavy_topics:
            continue
        s = schema or ""
        if LOG_SCHEMA.search(s) or (("level" in d) and ("msg" in d or "message" in d) and len(d) < 12):
            logs.append({"t": t, "level": _norm_level(s, d.get("level")), "name": d.get("name", topic),
                         "text": str(d.get("msg", d.get("message", ""))).strip()})
            continue
        if DIAG.search(s):
            for st in d.get("status", []):
                key = f"{st.get('hardware_id','')}/{st.get('name','')}"
                lv = st.get("level")
                lv = lv[0] if isinstance(lv, list) and lv else lv
                if diag_last.get(key) != lv:
                    diag_last[key] = lv
                    diag_changes.append({"t": t, "key": key, "level": lv, "message": st.get("message", "")})
        # pose / odometry recognised by schema name or by structure (pose.position / pose.pose.position)
        p = _get(d, "pose", "pose") if isinstance(_get(d, "pose", "pose"), dict) else _get(d, "pose")
        if isinstance(p, dict) and isinstance(p.get("position"), dict) and "x" in p["position"] and "cmd" not in topic:
            pos, ori = p["position"], p.get("orientation", {}) or {}
            pose.append((t, float(pos["x"]), float(pos.get("y", 0) or 0), _yaw(ori)))
        v_odom = _get(d, "twist", "twist", "linear", "x")
        if v_odom is not None and "cmd" not in topic:
            speed_meas.append((t, float(v_odom) * 1000.0))
        if TWIST.search(s) or "cmd_vel" in topic:
            v = _get(d, "twist", "linear", "x") if "twist" in d else _get(d, "linear", "x")
            if v is not None:
                speed_cmd.append((t, float(v) * 1000.0))
        if TF.search(s) and not pose:
            for tr in d.get("transforms", []):
                child = tr.get("child_frame_id", "")
                if child in BASE_FRAMES:
                    tt = tr.get("transform", {}) or {}
                    tl = tt.get("translation", {}) or {}
                    if "x" in tl:
                        pose.append((t, float(tl["x"]), float(tl.get("y", 0)), _yaw(tt.get("rotation", {}) or {})))
        if BATTERY.search(s):
            pct = d.get("percentage")
            if pct is not None:
                battery.append(float(pct) * (100 if float(pct) <= 1.0 else 1))
        if JOINTS.search(s):
            for n, v in zip(d.get("name", []) or [], d.get("position", []) or []):
                joints[n].append((t, float(v)))
        for k, v in _leaves(d):
            key = (topic, k)
            if last.get(key) != v:
                last[key] = v
                cw.writerow([f"{clk.rel(t):.3f}", clk.wall(t), topic, k, v])
                if len(series[f"{topic}:{k}"]) < 20000:
                    series[f"{topic}:{k}"].append((t, v))
    cf.close()

    # pose in mm (ROS uses metres)
    pose_mm = [(t, x * 1000, y * 1000, yaw) for t, x, y, yaw in pose]
    if not speed_meas and len(pose_mm) > 2:
        for (ta, xa, ya, _), (tb, xb, yb, _) in zip(pose_mm, pose_mm[1:]):
            if tb > ta:
                speed_meas.append((tb, math.hypot(xb - xa, yb - ya) / ((tb - ta) / 1e9)))
        facts["speed_source"] = "derived from pose (unsigned)"
    elif speed_meas:
        facts["speed_source"] = "odometry twist.linear.x (signed)"

    def at(seq, t):
        lo, hi, best = 0, len(seq) - 1, None
        while lo <= hi:
            mid = (lo + hi) // 2
            if seq[mid][0] <= t:
                best = seq[mid]
                lo = mid + 1
            else:
                hi = mid - 1
        return best

    grid = list(range(t0, t1 + 1, int(0.1e9)))
    motion = []
    if speed_meas:
        sp = [(at(speed_meas, t) or (0, None))[1] for t in grid]
        run = None
        runs = []
        for i, v in enumerate(sp):
            on = v is not None and abs(v) >= 15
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
            seg = {"start": grid[a], "end": grid[b], "duration_s": round((b - a) * 0.1, 1),
                   "direction": "negative speed" if sum(vs) < 0 else "positive speed",
                   "peak_mm_s": round(max(abs(v) for v in vs)), "distance_mm": round(dist)}
            pa, pb = at(pose_mm, grid[a]), at(pose_mm, grid[b])
            if pa and pb:
                seg["from_xy"] = (round(pa[1]), round(pa[2]))
                seg["to_xy"] = (round(pb[1]), round(pb[2]))
                seg["heading_deg"] = round(pb[3], 1) if pb[3] is not None else None
            motion.append(seg)
    facts["motion_segments"] = motion

    def joint_moves(axis):
        out = []
        for n, seq in joints.items():
            if not AXIS_NAME[axis].search(n) or len(seq) < 2:
                continue
            start = None
            for (ta, va), (tb, vb) in zip(seq, seq[1:]):
                moving = abs(vb - va) > 0.002
                if moving and start is None:
                    start = (ta, va)
                if not moving and start is not None:
                    if abs(va - start[1]) > 0.015:
                        out.append({"joint": n, "start": start[0], "end": ta, "from": round(start[1] * 1000, 1),
                                    "to": round(va * 1000, 1), "duration_s": round((ta - start[0]) / 1e9, 1)})
                    start = None
        return out

    facts["lift_moves"] = joint_moves("lift")
    facts["reach_moves"] = joint_moves("reach")

    with open(os.path.join(out_dir, "events.log"), "w") as ef:
        for l in logs:
            ef.write(f"{clk.wall(l['t'])} {l['level']:5} [{l['name']}] {l['text']}\n")
    facts["log_levels"] = dict(Counter(l["level"] for l in logs))
    facts["log_anomalies"] = [{"t": l["t"], "level": l["level"], "source": l["name"], "text": l["text"]}
                              for l in logs if l["level"] in ("WARN", "ERROR", "FATAL")]
    facts["diagnostics_changes"] = diag_changes

    flags = []
    for a in facts["log_anomalies"]:
        flags.append({"severity": "medium" if a["level"] == "WARN" else "high",
                      "what": f"{a['level']} log at {clk.wall(a['t'])} [{a['source']}]: {a['text'][:200]}"})
    for dc in diag_changes:
        if dc["level"] not in (0, None):
            sev = {1: "medium", 2: "high", 3: "medium"}.get(dc["level"], "medium")
            name = {1: "WARN", 2: "ERROR", 3: "STALE"}.get(dc["level"], dc["level"])
            flags.append({"severity": sev, "what": f"diagnostic {dc['key']} -> {name} at {clk.wall(dc['t'])}: {dc['message']}"})
    for k, seq in series.items():
        vals = {v for _, v in seq}
        if vals <= {0.0, 1.0} and FAULT_KEY.search(k) and 1.0 in vals:
            times = [clk.wall(t, False) for t, v in seq if v == 1.0][:5]
            flags.append({"severity": "high", "what": f"{k} became true at {', '.join(times)}"})

    # topic gaps
    gaps = []
    with open(os.path.join(out_dir, "topic_gaps.csv"), "w", newline="") as gf:
        w = csv.writer(gf)
        w.writerow(["topic", "count", "median_period_s", "max_gap_s", "max_gap_at"])
        for tp, ts in sorted(arrivals.items()):
            if len(ts) < 5:
                continue
            dts = [(b - a) / 1e9 for a, b in zip(ts, ts[1:])]
            med = median(dts)
            mx = max(dts)
            at_t = ts[dts.index(mx)]
            w.writerow([tp, len(ts), f"{med:.4f}", f"{mx:.3f}", clk.wall(at_t)])
            if med > 0 and mx > max(5 * med, 1.0):
                gaps.append({"topic": tp, "gap_s": round(mx, 2), "at": at_t})
                flags.append({"severity": "medium", "what": f"{tp}: no messages for {mx:.2f} s from {clk.wall(at_t)} (normal period {med:.3f} s)"})

    health = {}
    if battery:
        health["battery"] = {"min": min(battery), "max": max(battery), "first": battery[0], "last": battery[-1]}
        if min(battery) < 25:
            flags.append({"severity": "medium", "what": f"battery low: {min(battery):.0f}%"})
    if speed_cmd:
        health["commanded_speed_mm_s"] = {"min": round(min(v for _, v in speed_cmd)), "max": round(max(v for _, v in speed_cmd))}
    health["heavy_topics_counted_only"] = sorted(heavy_topics)
    empty = [c["topic"] for c in inv["channels"] if c["count"] == 0]
    if empty:
        health["empty_topics"] = empty
    facts["health"] = health
    order = {"high": 0, "medium": 1, "low": 2}
    facts["flags"] = sorted(flags, key=lambda f: order[f["severity"]])
    facts["topic_gaps"] = gaps

    cols = []
    with open(os.path.join(out_dir, "timeline.csv"), "w", newline="") as tf:
        w = csv.writer(tf)
        cols = ["speed", "x", "y", "yaw"]
        w.writerow(["t_rel_s", "wall"] + cols)
        for i in range(0, len(grid), 10):
            t = grid[i]
            s = at(speed_meas, t) if speed_meas else None
            p = at(pose_mm, t) if pose_mm else None
            w.writerow([f"{clk.rel(t):.1f}", clk.wall(t, False),
                        f"{s[1]:.0f}" if s else "", f"{p[1]:.0f}" if p else "", f"{p[2]:.0f}" if p else "",
                        f"{p[3]:.1f}" if p and p[3] is not None else ""])
    facts["timeline_columns"] = cols
    for k in ("methods", "method_steps", "positions", "load_events", "scans", "lift_events", "reach_events"):
        facts.setdefault(k, [])
    facts["safety"] = {"field_changes": [], "mute_events": [], "alarms": [], "other": []}
    facts["_clock"] = clk
    return facts
