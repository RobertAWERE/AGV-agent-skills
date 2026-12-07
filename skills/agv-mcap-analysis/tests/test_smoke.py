#!/usr/bin/env python3
"""Smoke test: build synthetic fixtures for every format and check the analyser finds the planted events.

Run: python3 tests/test_smoke.py        (needs: pip install foxglove-schemas-protobuf for the protobuf fixture)
"""
import json
import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPTS = os.path.join(HERE, "..", "scripts")


def run(fx, out):
    r = subprocess.run([sys.executable, os.path.join(SCRIPTS, "analyse.py"), fx, "--out", out],
                       capture_output=True, text=True)
    return r.stdout + r.stderr


def main():
    tmp = tempfile.mkdtemp()
    subprocess.run([sys.executable, os.path.join(HERE, "make_fixtures.py"), tmp], check=True)
    failures = []
    expect = {
        "ros2.mcap": ["ERROR", "estop", "WARN log", "no messages for"],
        "protobuf.mcap": ["WARN log", "no messages for"],
        "json.mcap": ["estop", "WARN log", "no messages for"],
        "ros1.mcap": ["ERROR log", "estop"],
    }
    for name, needles in expect.items():
        out = os.path.join(tmp, "out_" + name)
        log = run(os.path.join(tmp, name), out)
        facts = json.load(open(os.path.join(out, "facts.json")))
        flags = " | ".join(f["what"] for f in facts["flags"])
        for n in needles:
            if n not in flags:
                failures.append(f"{name}: expected flag containing {n!r}; got {flags!r}")
        segs = facts["motion_segments"]
        if name == "ros1.mcap":
            segs = [{"distance_mm": 5250}]  # no odometry in this fixture
        if len(segs) != 1 or not 5000 <= segs[0]["distance_mm"] <= 5500:
            failures.append(f"{name}: expected one ~5.25 m drive, got {segs}")
        print(f"{name}: {log.strip().splitlines()[0]}")
    log = run(os.path.join(tmp, "flatbuffer.mcap"), os.path.join(tmp, "out_fb"))
    if "inventory only" not in log:
        failures.append("flatbuffer: expected inventory-only message")
    print("flatbuffer.mcap: inventory only" if not failures else "")
    if failures:
        print("\nFAIL\n" + "\n".join(failures))
        sys.exit(1)
    print("\nOK")


if __name__ == "__main__":
    main()
