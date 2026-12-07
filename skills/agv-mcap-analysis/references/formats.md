# MCAP formats and how this skill handles them

MCAP is a container: a file has a header (with a **profile** string), then **schemas**, **channels**
(topic + message encoding + schema) and **messages** (log time, publish time, bytes), usually grouped in compressed
chunks and indexed by a summary section at the end. The profile and the encodings decide how messages are decoded.
Specification: https://mcap.dev/spec. Registry of well-known profiles and encodings: https://mcap.dev/spec/registry.

## Detection order (`scripts/mcap_common.py::detect_format`)

1. **ion-csvtomcap**: profile `CSVtoMCAP`, **or** at least 5 of the Ion fingerprint topics (`/log`, `/diagnostics`,
   `/DI`, `/DO`, `/NI`, `/NO`, `/x90`, `/system_info`) together with JSON messages.
2. **ros2**: profile `ros2`, or any channel with message encoding `cdr`.
3. **ros1**: profile `ros1`, or message encoding `ros1`.
4. **protobuf**: message encoding `protobuf`.
5. **json**: message encoding `json` that is not Ion.
6. **unsupported**: anything else (flatbuffer, cbor, msgpack, custom). Inventory only.

Always state the detected format and its evidence (the inventory prints both).

## Per-format notes

### ion-csvtomcap (KION / Dematic Ion Core, KAB-PC + KAB-SAFE)
- Written by a CSV-to-MCAP converter (`mcap go`). JSON payloads, `jsonschema` schemas with ROS-style type names
  (`diagnostic_msgs/DiagnosticArray`, `rosgraph_msgs/Log`, `sensor_msgs/LaserScan`, ...). It is **not** a ROS bag.
- `/DI`, `/DO`, `/NI`, `/NO` and `/diagnostics` messages each carry a **rotating subset** of signals. A single message
  is never a full snapshot, so the extractor keeps the last value of every signal and records only the changes.
- Units: millimetres, mm/s, degrees. Timestamps are `log_time` in nanoseconds (UTC epoch).
- Full signal reference: `ion-csvtomcap.md`.

### ros2
- Decoded with `mcap-ros2-support`. Pose is in **metres** and converted to mm. Speed comes from
  `twist.twist.linear.x` (m/s → mm/s).
- Logs: `rcl_interfaces/msg/Log`, levels 10 DEBUG, 20 INFO, 30 WARN, 40 ERROR, 50 FATAL.
- `diagnostic_msgs/DiagnosticStatus.level` is a byte: 0 OK, 1 WARN, 2 ERROR, 3 STALE.
- Pose comes from any message with `pose.position` (or `pose.pose.position`), or from TF where the child frame is `base_link`,
  `base_footprint`, `agv` or `base`. Topics with `cmd` in the name count as **commanded** speed, not measured speed.
- Lift and reach come from `sensor_msgs/JointState` joints whose names match `lift|mast|fork_height` or `reach|pantograph`.

### ros1
- Decoded with `mcap-ros1-support`. Handling is the same as ROS 2, except that `rosgraph_msgs/Log` levels are 1 DEBUG, 2 INFO, 4 WARN, 8 ERROR, 16 FATAL.

### protobuf
- Decoded with `mcap-protobuf-support` (descriptors are embedded in the file). Converted with `MessageToDict`, which keeps the field names.
- Foxglove schemas: `foxglove.PoseInFrame`, `foxglove.PosesInFrame`, `foxglove.FrameTransform(s)`, `foxglove.Log`
  (level enum DEBUG/INFO/WARNING/ERROR/FATAL).

### json (non-Ion)
- Recognised by structure only, because schema names are arbitrary. Pose: `pose.position.{x,y}`. Speed: `twist.twist.linear.x` or
  `twist.linear.x`. Logs: objects with `level` plus `msg` or `message`.
- Units are unknown. ROS conventions (metres) are assumed, so say so in the narration if the magnitudes look wrong.

### unsupported
- Report the inventory (topics, rates, schemas) and say which decoder is missing. Do not guess the payload contents.

## Stop analysis (all formats with a speed signal)
- Uses the raw speed samples (Ion: `NI_DriveSpeed` at 10 ms; ROS/JSON: odometry `twist.linear.x`, or speed derived from pose,
  capped at 100 Hz). The digest states the resolution.
- Braking start = the last sample still at cruise speed (5-sample median, so noise spikes are ignored). Standstill = the first sample
  at or below the standstill threshold. Passing through zero into the other direction is a direction change, not a stop;
  a standstill shorter than 0.2 s that continues in the same direction is a stop marked *momentary*.
- Class: *safety stop* (E-stop / safety / error trigger within 1 s before braking), *planned* (order step, trajectory end,
  distance-to-stop ≈ 0, or the command ramped down first), *safety stop (protective field)*, *imposed* (command still high
  while slowing), *unexplained* (Ion) or *stopped (no cause recorded)* (generic formats, which rarely log intent).

## Generic checks (all decodable formats)
- **Units** (JSON/ROS): pose coordinates beyond 5 km are assumed to be millimetres, and the digest's *Units note* says which unit was used.
- **Localisation jumps**: pose steps faster than 5 m/s are ignored as motion and listed under Data quality.
- **Decode accounting**: messages that failed to decode, or had no decoder, are counted per topic under Data quality.
- **Topic dropouts**: a gap larger than 5 × the median period (and > 1 s) is flagged (`topic_gaps.csv`).
- **Fault booleans**: any boolean whose topic or field name matches `estop|emergency|fault|error|collision|protective_stop|bumper`
  and becomes true.
- **Heavy topics** (point clouds, images, laser scans, maps, markers) are counted but not decoded.
- **Truncated files** (no summary, or cut mid-chunk) are read up to the damage, and the inventory says so. Data in an incomplete final chunk cannot be recovered.
