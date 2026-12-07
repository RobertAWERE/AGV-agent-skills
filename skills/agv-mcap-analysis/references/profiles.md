# Vehicle profiles

A profile is a small JSON file that tells the scripts **what the signals are called on this truck and what they mean**.
The defaults live in `profiles/`:

| File | Used for |
|---|---|
| `ion-default.json` | Ion Core `CSVtoMCAP` exports (made on a Standard_Reach reach truck) |
| `generic.json` | ROS 1, ROS 2, protobuf, JSON |

Pass your own with `--profile my_truck.json`. It is **merged** over the default, so it only needs the parts that differ.

## When you need one
- The digest's Data quality says **"signals not found (profile names may not match this vehicle)"**.
- The truck is a different type (counterbalance, tugger, pallet truck) and conventions differ (speed sign, reach).
- You want different stop thresholds (for example a 5 mm/s standstill threshold for slow precision moves).

## Sections

```jsonc
{
  "name": "Counterbalance CB-14",
  "signals": {                       // role -> candidate signal names, first match wins
    "speed":     ["NI_DriveSpeed"],  // measured drive speed, mm/s (signed)
    "cmd_speed": ["Drive1.Velocity.Generator velocity [mm/s]"],   // commanded speed: planned vs imposed stops
    "dist_to_stop": ["PathProc.Metrics.Distance to stop [mm]"],   // 0 = planner's stop point reached
    "lift":      ["Lift1.Position.Actual position [mm]"],
    "reach":     ["NI_ReachEnc"]
    // also: x, y, phi, steer, field, todo, battery, loc_quality, loc_beacons, loaded, estop_ok, estop_pushed, drive_brake
  },
  "full_rate_signals": ["speed", "cmd_speed"],   // kept at full sample rate for stop timing
  "conventions": {                   // printed in the digest; used in the narration
    "negative_speed": "forks first [verify]",
    "positive_speed": "drive first [verify]"
  },
  "thresholds": {
    "moving_mm_s": 15,               // above this = driving
    "standstill_mm_s": 10,           // at or below this = stopped
    "stop_min_speed_mm_s": 20,       // ignore stops from slower than this
    "trigger_lookback_s": 1.0,       // look this far before braking for a trigger
    "planned_todo_mm": 60,           // "distance to do" at or below this at standstill = trajectory complete
    "planned_dist_to_stop_mm": 60,
    "planned_marker_window_s": 1.5,  // a planned marker this close to standstill makes the stop planned
    "imposed_margin_mm_s": 30        // command above actual by more than this (or 15 % of speed) = imposed
  },
  "safety_triggers": {               // regexes on boolean signal names
    "signal_regex": "EmerStop|ESTOP_OK|BRAKE_ERROR|COLLISION",   // hard triggers -> "safety stop"
    "field_regex":  "SafeField1|PLS_.*STOP",                     // field triggers (often muted near racks)
    "brake_regex":  "DriveBrake|BrakeActive"                      // brake outputs: context only
  }
}
```

To find the right names: run `analyse.py` once, then `query.py <out> signals <part of a name>`.
