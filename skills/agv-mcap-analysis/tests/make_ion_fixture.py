#!/usr/bin/env python3
"""Synthetic Ion CSVtoMCAP recording (no real vehicle data) used to test the Ion path.

Scenario (30 s):
  0.0  PICK_001 running, step 40 "Drive to load window"
  1.0  drive with negative speed, ramp to -800 mm/s
 10.00 E-stop button pressed (DI_OBR1_EmerStopPshd=1, DI_SAF_ESTOP_OK=0), KAB-SAFE logs an emergency stop
 10.00-10.35 speed ramps to 0 (unplanned stop) -> expected: stop with trigger E-stop, ~0.35 s, ~140 mm
 12.0  ERROR log "Drive emergency stop"
 20.0  E-stop released
 22-26 drive positive to 300 mm/s, planned stop at trajectory end (distance to do -> 0, Traject Break)
 27-29 lift 80 -> 480 mm, position check success
  Wi-Fi rows include an "N/A" RSSI (malformed value) and a roam to a second access point
  One /NI message is corrupt JSON

Usage: python3 make_ion_fixture.py OUT.mcap [CYCLES]
  CYCLES repeats the 30 s scenario (e.g. 120 = one hour) to test long recordings.
"""
import json
import sys

from mcap.writer import Writer

T0 = 1_796_040_000_000_000_000
MS = 1_000_000


def main(path, cycles=1):
    with open(path, "wb") as f:
        w = Writer(f)
        w.start(profile="CSVtoMCAP", library="fixture")
        ids = {}
        for topic, schema in [("/log", "rosgraph_msgs/Log"), ("/x90", "rosgraph_msgs/Log"), ("/DI", "diagnostic_msgs/DiagnosticArray"),
                              ("/DO", "diagnostic_msgs/DiagnosticArray"), ("/NI", "diagnostic_msgs/DiagnosticArray"),
                              ("/NO", "diagnostic_msgs/DiagnosticArray"), ("/diagnostics", "diagnostic_msgs/DiagnosticArray"),
                              ("/system_info", "keyvalue_msgs/keyvalue"), ("/wifi_metrics", "wifi_msgs/WifiMetrics")]:
            s = w.register_schema(schema, "jsonschema", b"{}")
            ids[topic] = w.register_channel(topic, "json", s)

        off = {"ms": 0}

        def put(topic, t_ms, d, raw=None):
            t = T0 + int((t_ms + off["ms"]) * MS)
            w.add_message(ids[topic], log_time=t, publish_time=t, data=raw if raw is not None else json.dumps(d).encode())

        def arr(name, hid, kv):
            return {"status": [{"level": 0, "name": name, "message": "values", "hardware_id": hid,
                                "values": [{"key": k, "value": f"{v:.6f}"} for k, v in kv.items()]}]}

        def log(t_ms, text, name="MethMngr", level=2, topic="/log"):
            put(topic, t_ms, {"level": level, "name": name, "msg": text})

        put("/system_info", 0, {"status": [{"key": "SystemInfo : 1", "value": "Core version         : Ion Core V0.0.0-fixture"},
                                           {"key": "SystemInfo : 13", "value": "Vehicle ID number    : FIXTURE-001   (from KAB-PC)"}]})
        x = 100000.0
        for cyc in range(cycles):
            off["ms"] = cyc * 30000
            log(0, "MSG0153 : Method executing Method : PICK_001 , Step 40: Drive to load window")

            estop = 0
            lift = 80.0
            for i in range(0, 30000, 20):  # 50 Hz signal stream
                s = i / 1000.0
                if 1.0 <= s < 10.0:
                    v = -min(800.0, (s - 1.0) * 400.0)
                elif 10.0 <= s < 10.35:
                    v = -800.0 * (1 - (s - 10.0) / 0.35)
                elif 22.0 <= s < 26.0:
                    v = min(300.0, (s - 22.0) * 300.0) if s < 25.0 else 300.0 * (26.0 - s)
                else:
                    v = 0.0
                x += -v * 0.02 if v < 0 else -v * 0.02
                if 27.0 <= s <= 29.0:
                    lift = 80.0 + (s - 27.0) * 200.0
                estop = 1 if 10.0 <= s < 20.0 else 0
                # commanded (generator) speed: keeps cruising through the E-stop (stop is imposed), ramps down for the planned stop
                cmd = -800.0 if 9.0 <= s < 10.5 else v
                todo = max(0.0, 1000.0 - (s - 22.0) * 260.0) if 22.0 <= s < 26.0 else (0.0 if s >= 26.0 else 5000.0)
                if i == 5000 and cyc == 0:
                    put("/NI", i, None, raw=b"{not json")
                    continue
                put("/NI", i, arr("DriveSpeed", "NI", {"NI_DriveSpeed | [mm/s]": round(v), "NI_BATTERY_CORE | [%]": 64.0}))
                put("/diagnostics", i, {"status": [
                    {"level": 0, "name": "Position", "message": "PosFus values", "hardware_id": "PosFus",
                     "values": [{"key": "Position x [mm]", "value": f"{x:.1f}"}, {"key": "Position y [mm]", "value": "25000.0"},
                                {"key": "Position phi [deg]", "value": "180.0"}]},
                    {"level": 0, "name": "Velocity", "message": "Drive values", "hardware_id": "Drive1",
                     "values": [{"key": "Generator velocity [mm/s]", "value": f"{cmd:.1f}"}]},
                    {"level": 0, "name": "Position", "message": "Lift1 values", "hardware_id": "Lift1",
                     "values": [{"key": "Actual position [mm]", "value": f"{lift:.1f}"}]},
                    {"level": 0, "name": "Metrics", "message": "PathProc values", "hardware_id": "PathProc",
                     "values": [{"key": "Distance to do [mm]", "value": f"{todo:.0f}"},
                                {"key": "Distance to stop [mm]", "value": f"{todo:.0f}"}]}]})
                put("/DI", i, arr("SAF", "DI", {"DI_OBR1_EmerStopPshd | [bool]": estop, "DI_SAF_ESTOP_OK | [bool]": 1 - estop,
                                                "DI_IO_WATCHDOG1 | [bool]": (i // 20) % 2}))
                brake = 1 if (s < 1.0 or 10.36 <= s < 22.0 or s >= 26.05) else 0
                put("/DO", i, arr("OBR1", "DO", {"DO_OBR1_DriveBrake | [bool]": brake}))

            log(9990, "PLS[2] long field selected", name="FAILSAFE")
            put("/x90", 10000, {"level": 2, "name": "KAB-SAFE 1 KAB-SAFE", "msg": "Emergency stop button pressed"})
            put("/x90", 10005, {"level": 2, "name": "KAB-SAFE 1 KAB-SAFE", "msg": "Safety field has changed to        114. Vx:       -800 Vy:          0"})
            log(12000, "MSG0099 : Application error Drive emergency stop", name="ApplCtrl", level=8)
            log(21900, "MSG0153 : Method executing Method : PICK_001 , Step 41: Drive to load")
            log(26050, "MSG0155 : Methods path control Traject Break (ActVel:5)")
            log(26060, "MSG0153 : Method executing Method : PICK_001 , Step 45: Lift Up Load")
            log(27000, "MSG0018 : Application info Lift 0: Movement Start Requested. Target: 480.0 mm (Act: 80.0)", name="LIFT")
            log(29200, "MSG0018 : Application info Lift 0: Position Check Success (Act: 480.0, Sp: 480.0)", name="LIFT")
            for k in range(30):
                rssi = "N/A" if k == 5 else f"-{50 + k % 4} dBm"
                bssid = "aa:aa:aa:aa:aa:01" if k < 20 else "aa:aa:aa:aa:aa:02"
                put("/wifi_metrics", k * 1000, {"status": [
                    {"time": "", "topic": "acu.X.radiod.log.metric.wifi-sta.rssi", "message": [rssi]},
                    {"time": "", "topic": "acu.X.radiod.log.metric.wifi-sta.bssid", "message": [bssid]},
                    {"time": "", "topic": "acu.X.radiod.log.metric.wifi-sta.state", "message": ["COMPLETED"]},
                    {"time": "", "topic": "acu.X.radiod.log.metric.wifi-sta.linkspeed", "message": ["150 Mbps"]}]})
        w.finish()


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "ion_fixture.mcap", int(sys.argv[2]) if len(sys.argv) > 2 else 1)
