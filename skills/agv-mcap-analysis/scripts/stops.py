"""Stop analysis on raw speed samples (no resampling).

For every time the vehicle comes to a standstill from a meaningful speed, report:
  braking start, standstill time, speed at braking start, braking time, stopping distance,
  mean and peak deceleration, what happened just before (triggers), the classification
  (planned / safety stop / unexplained) and the time resolution of the measurement.

Timing can never be better than the speed signal's update interval; every stop carries
`resolution_ms` so the narration can say how precise the numbers are.
"""
from __future__ import annotations

from statistics import median


def _abs(v):
    return abs(v) if v is not None else 0.0


def find_stops(t: list[int], v: list[float], th: dict, triggers: list[dict] | None = None,
               planned_markers: list[tuple[int, str]] | None = None) -> tuple[list[dict], float | None]:
    """t: ns timestamps (ascending), v: speed mm/s (signed) at those times, as received (change-only is fine).

    triggers: [{"t": ns, "kind": "safety"|"brake"|"error", "text": str}]
    planned_markers: [(ns, text)] events that mean "the vehicle meant to stop here" (trajectory end, target reached).
    Returns (stops, resolution_ms).
    """
    triggers = sorted(triggers or [], key=lambda x: x["t"])
    planned_markers = sorted(planned_markers or [])
    n = len(t)
    if n < 3:
        return [], None
    standstill = th.get("standstill_mm_s", 10)
    min_speed = th.get("stop_min_speed_mm_s", 50)
    lookback_s = th.get("trigger_lookback_s", 1.0)
    win_s = th.get("planned_marker_window_s", 1.5)
    tol = max(standstill, 15)

    dts = [(t[i + 1] - t[i]) / 1e6 for i in range(n - 1) if t[i + 1] > t[i] and _abs(v[i]) > standstill]
    resolution_ms = round(median(dts), 1) if dts else None

    stops = []
    i = 1
    while i < n:
        if _abs(v[i]) <= standstill < _abs(v[i - 1]):
            # standstill candidate at i: must hold >= 0.2 s (or to the end), otherwise it is a direction change
            j = i
            while j + 1 < n and _abs(v[j + 1]) <= standstill:
                j += 1
            held = (t[j + 1] - t[i]) / 1e9 if j + 1 < n else float("inf")
            note = None
            if held < 0.2 and j + 1 < n:
                if (v[j + 1] or 0) * (v[i - 1] or 0) < 0:  # passes through zero into the other direction
                    i = j + 1
                    continue
                note = f"momentary standstill: moving again in the same direction after {held * 1000:.0f} ms"
            # walk back to braking start: the last point where |v| stopped rising
            k = i - 1
            t_limit = t[i] - int(10e9)
            # walk back through the braking ramp and any cruise plateau; stop where the vehicle was clearly slower
            # (the acceleration phase) or moving the other way
            while k - 1 >= 0 and t[k - 1] >= t_limit and _abs(v[k - 1]) > standstill and \
                    _abs(v[k - 1]) >= _abs(v[k]) - tol and \
                    (v[k - 1] or 0) * (v[i - 1] or 0) >= 0:
                k -= 1
            # braking starts at the last sample that was still at cruise speed. Use a 5-sample median so
            # that noise spikes during the cruise are not mistaken for the peak.
            idx = list(range(k, i))
            sm = {m: sorted(_abs(v[q]) for q in range(max(k, m - 2), min(i, m + 3)))[len(range(max(k, m - 2), min(i, m + 3))) // 2]
                  for m in idx}
            v0 = max(sm.values())
            band = max(tol, 0.05 * v0)
            kk = max(m for m in idx if sm[m] >= v0 - band)
            v0 = sm[kk]  # speed when braking began
            if v0 >= min_speed:
                t_brake, t_stop = t[kk], t[i]
                dist = sum((_abs(v[m]) + _abs(v[m + 1])) / 2 * (t[m + 1] - t[m]) / 1e9 for m in range(kk, i))
                dur = (t_stop - t_brake) / 1e9
                peak_dec = 0.0
                for m in range(kk, i):
                    dt = (t[m + 1] - t[m]) / 1e9
                    if dt > 0:
                        peak_dec = max(peak_dec, (_abs(v[m]) - _abs(v[m + 1])) / dt)
                lo = t_brake - int(lookback_s * 1e9)
                near = [tr for tr in triggers if lo <= tr["t"] <= t_stop]
                hard = [tr for tr in near if tr["kind"] in ("safety", "error")]
                fields = [tr for tr in near if tr["kind"] == "field"]
                brakes = [tr for tr in near if tr["kind"] == "brake"]
                planned = [(pt, txt) for pt, txt in planned_markers if t_stop - win_s * 1e9 <= pt <= t_stop + win_s * 1e9]
                if hard:
                    cls, safety = "safety stop", hard
                elif planned:
                    cls, safety = "planned", []
                elif fields:
                    cls, safety = "safety stop (protective field)", fields
                else:
                    cls, safety = "unexplained", []
                st = {"t_brake": t_brake, "t_standstill": t_stop, "speed_mm_s": round(v0),
                      "direction": "negative" if (v[kk] or 0) < 0 else "positive",
                      "braking_s": round(dur, 3), "distance_mm": round(dist), "mean_decel_m_s2": round(v0 / 1000 / dur, 2) if dur > 0 else None,
                      "peak_decel_m_s2": round(peak_dec / 1000, 2), "class": cls,
                      "triggers": [{"t": tr["t"], "kind": tr["kind"], "text": tr["text"]} for tr in near][:8],
                      "planned_markers": [{"t": pt, "text": txt} for pt, txt in planned][:3],
                      "resolution_ms": resolution_ms}
                if note:
                    st["note"] = note
                if safety:
                    t_trig = safety[0]["t"]
                    st["first_trigger"] = safety[0]["text"]
                    st["trigger_to_braking_ms"] = round((t_brake - t_trig) / 1e6, 1)
                    st["trigger_to_standstill_ms"] = round((t_stop - t_trig) / 1e6, 1)
                if brakes:
                    st["brake_output_ms_after_braking_start"] = round((brakes[0]["t"] - t_brake) / 1e6, 1)
                stops.append(st)
            i = j + 1
            continue
        i += 1
    if n and _abs(v[-1]) > standstill:
        stops.append({"t_brake": None, "t_standstill": None, "class": "still moving at end of recording",
                      "speed_mm_s": round(_abs(v[-1])), "triggers": [], "resolution_ms": resolution_ms})
    return stops, resolution_ms


def classify_commanded(st: dict, cmd_at, act_at, th: dict) -> None:
    """Compare commanded (setpoint) and actual speed during braking.

    Planned stop: the command ramps down first and the vehicle follows (|cmd| <= |actual| + margin).
    Imposed stop: the vehicle slows while the command is still high (safety system, brake, obstacle).
    """
    tb, ts = st["t_brake"], st["t_standstill"]
    margin = max(th.get("imposed_margin_mm_s", 30), 0.15 * st["speed_mm_s"])
    above = 0
    points = []
    for frac in (0.25, 0.5, 0.75):
        tt = tb + int((ts - tb) * frac)
        c, a = cmd_at(tt), act_at(tt)
        if c is None or a is None:
            return
        points.append((round(c), round(a)))
        if abs(c) > abs(a) + margin:
            above += 1
    st["commanded_vs_actual_mm_s"] = points  # at 25 %, 50 %, 75 % of the braking time
    imposed = above >= 2
    st["commanded_by_planner"] = not imposed
    if imposed and st["class"] in ("planned", "unexplained"):
        st["class"] = "imposed (commanded speed still high)"
    elif not imposed and st["class"] == "unexplained":
        st["class"] = "planned"
        st.setdefault("planned_markers", []).append({"t": tb, "text": "commanded speed ramped down ahead of the actual speed"})
