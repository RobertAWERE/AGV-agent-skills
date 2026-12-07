#!/usr/bin/env python3
"""Regression tests: build synthetic recordings for every format plus stress cases and check the analyser.

Run: python3 tests/test_smoke.py   (protobuf fixture needs: pip install foxglove-schemas-protobuf)
Exit code 0 = all passed.
"""
import json
import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPTS = os.path.join(HERE, "..", "scripts")
FAIL = []


def run(*args):
    r = subprocess.run([sys.executable, *args], capture_output=True, text=True)
    return r.returncode, r.stdout + r.stderr


def analyse(fx, out, *extra):
    code, log = run(os.path.join(SCRIPTS, "analyse.py"), fx, "--out", out, *extra)
    facts_p = os.path.join(out, "facts.json")
    return code, log, (json.load(open(facts_p)) if os.path.exists(facts_p) else None)


def check(name, cond, detail=""):
    print(("PASS " if cond else "FAIL ") + name + ("" if cond else f"  -> {detail}"))
    if not cond:
        FAIL.append(name)


def flags_text(f):
    return " | ".join(x["what"] for x in f["flags"])


def main():
    tmp = tempfile.mkdtemp()
    run(os.path.join(HERE, "make_fixtures.py"), tmp)
    run(os.path.join(HERE, "make_ion_fixture.py"), os.path.join(tmp, "ion.mcap"))

    # --- Ion path: E-stop stop measured from raw samples, planned stop, robustness
    code, log, f = analyse(os.path.join(tmp, "ion.mcap"), os.path.join(tmp, "o_ion"), "--tz", "Europe/Brussels")
    check("ion: analysis ran", code == 0 and f is not None, log[-500:])
    if f:
        safety = [s for s in f["stops"] if s["class"] == "safety stop"]
        check("ion: one safety stop", len(safety) == 1, [s["class"] for s in f["stops"]])
        if safety:
            s = safety[0]
            check("ion: braking time 0.36 s", abs(s["braking_s"] - 0.36) <= 0.03, s["braking_s"])
            check("ion: stopping distance ~140 mm", 120 <= s["distance_mm"] <= 160, s["distance_mm"])
            check("ion: trigger is the E-stop", "EmerStop" in s.get("first_trigger", ""), s.get("first_trigger"))
            check("ion: trigger->standstill ~360 ms", abs(s["trigger_to_standstill_ms"] - 360) <= 25, s["trigger_to_standstill_ms"])
            check("ion: commanded speed shows imposed stop", s.get("commanded_by_planner") is False, s.get("commanded_vs_actual_mm_s"))
        check("ion: planned stop recognised", any(s["class"] == "planned" for s in f["stops"]), [s["class"] for s in f["stops"]])
        dq = " | ".join(f["data_quality"])
        check("ion: corrupt message reported, not fatal", "corrupt" in dq, dq)
        check("ion: bad Wi-Fi value reported, not fatal", "RSSI" in dq, dq)
        check("ion: no section crashed", not f.get("section_errors"), f.get("section_errors"))
        check("ion: E-stop flagged", "emergency stop button pressed" in flags_text(f), flags_text(f))
        check("ion: order still running at end", f["methods"] and f["methods"][-1].get("running_at_end"), f["methods"])
        dg = open(os.path.join(tmp, "o_ion", "digest.md")).read()
        check("ion: digest has tester summary and stop table", "## Tester summary" in dg and "## Stops" in dg)

    # --- query tool on the Ion output
    code, out = run(os.path.join(SCRIPTS, "query.py"), os.path.join(tmp, "o_ion"), "around", "13:00:10", "--window", "0.5")
    check("query around shows E-stop", code == 0 and "EmerStopPshd = 1" in out and "Emergency stop" in out, out[-400:])
    code, out = run(os.path.join(SCRIPTS, "query.py"), os.path.join(tmp, "o_ion"), "stops")
    check("query stops lists the safety stop", "safety stop" in out, out[-300:])
    code, out = run(os.path.join(SCRIPTS, "query.py"), os.path.join(tmp, "o_ion"), "signal", "DriveBrake", "--from", "+10", "--to", "+11")
    check("query signal in window", "DO_OBR1_DriveBrake" in out, out[-300:])

    # --- zoom window
    code, log, f = analyse(os.path.join(tmp, "ion.mcap"), os.path.join(tmp, "o_zoom"), "--tz", "Europe/Brussels", "--from", "+20", "--to", "+29")
    dg = open(os.path.join(tmp, "o_zoom", "digest.md")).read()
    check("zoom: window applied", "Zoomed to" in dg and "Emergency stop button pressed" not in dg.split("## Event timeline")[1], dg[:300])

    # --- generic formats
    expect = {"ros2.mcap": ["ERROR", "estop", "WARN log", "no messages for"],
              "protobuf.mcap": ["WARN log", "no messages for"],
              "json.mcap": ["estop", "WARN log", "no messages for"],
              "ros1.mcap": ["ERROR log", "estop"]}
    for name, needles in expect.items():
        code, log, f = analyse(os.path.join(tmp, name), os.path.join(tmp, "o_" + name))
        if f is None:
            check(f"{name}: analysis ran", False, log[-400:])
            continue
        ft = flags_text(f)
        for n in needles:
            check(f"{name}: flag '{n}'", n in ft, ft)
        if name != "ros1.mcap":
            segs = f["motion_segments"]
            check(f"{name}: one ~5.25 m drive", len(segs) == 1 and 5000 <= segs[0]["distance_mm"] <= 5500, segs)
            check(f"{name}: stop detected", any(s.get("t_brake") for s in f["stops"]), f["stops"])
        check(f"{name}: no section crashed", not f.get("section_errors"), f.get("section_errors"))
    code, log = run(os.path.join(SCRIPTS, "analyse.py"), os.path.join(tmp, "flatbuffer.mcap"), "--out", os.path.join(tmp, "o_fb"))
    check("flatbuffer: inventory only, no crash", code == 0 and "inventory only" in log, log[-300:])

    # --- stress cases
    sys.path.insert(0, HERE)
    from make_fixtures import stress
    stress(tmp)
    code, log, f = analyse(os.path.join(tmp, "mm_jump.mcap"), os.path.join(tmp, "o_mm"))
    check("units: millimetres detected", f and "millimetres" in f.get("units_note", ""), f and f.get("units_note"))
    check("pose jump: reported, not driven", f and any("position jumps" in d for d in f["data_quality"]) and not f["motion_segments"],
          f and (f["data_quality"], f["motion_segments"]))
    code, log, f = analyse(os.path.join(tmp, "same_ts.mcap"), os.path.join(tmp, "o_same"))
    check("one timestamp: warned", f and any("one timestamp" in d for d in f["data_quality"]), f and f["data_quality"])
    code, log, f = analyse(os.path.join(tmp, "mm_jump.mcap"), os.path.join(tmp, "o_tz"), "--tz", "Europe/Brusels")
    check("bad time zone: falls back to UTC", code == 0 and f and any("unknown time zone" in d for d in f["data_quality"]), log[-300:])

    # --- batch mode over a folder (includes broken files)
    code, log = run(os.path.join(SCRIPTS, "analyse.py"), tmp, "--out", os.path.join(tmp, "batch"))
    idx = os.path.join(tmp, "batch", "index.md")
    check("batch: index written despite broken files", code == 0 and os.path.exists(idx), log[-400:])

    print("\n" + ("OK" if not FAIL else f"FAILED: {len(FAIL)}\n- " + "\n- ".join(FAIL)))
    sys.exit(1 if FAIL else 0)


if __name__ == "__main__":
    main()
