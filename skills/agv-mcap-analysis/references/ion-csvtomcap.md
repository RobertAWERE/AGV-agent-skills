# Ion Core CSVtoMCAP export: signal reference

Signal names and conventions are set in `profiles/ion-default.json`. For another truck type, copy it and pass
`--profile` (see `profiles.md`).

Built from a Standard_Reach (reach truck) export: Ion Core 26.4.x, KAB-SAFE 7.9.x, three KAB-SAFE modules.
Items marked **[verify]** were inferred from how the signals behaved in one recording. They held there but are not
documented facts, so confirm them on a new vehicle type before relying on them.

## Topics

| Topic | Type (schema name) | Content |
|---|---|---|
| `/system_info` | keyvalue_msgs/keyvalue | One snapshot: Ion Core, application, configuration, KAB-SAFE versions and CRCs, vehicle ID, run time, truck hours, RCU versions |
| `/ensvar` | ensvar_msgs/ensvar | One snapshot of every parameter (symbol, internal value, unit value, description), exported to `parameters.csv` |
| `/log` | rosgraph_msgs/Log | Application event log. `name` = module (MethMngr, ApplCtrl, LIFT, FAILSAFE, CAN, LADARPOS, PATHPROC, Carriage, MANCTRL, FailSafe), `msg` = `MSGnnnn : <category> <text>` |
| `/x90` | rosgraph_msgs/Log | KAB-SAFE user and debug log: field switches, muting, infringement, PDM |
| `/appldia` | rosgraph_msgs/Log | Application diagnostics (may be empty) |
| `/diagnostics` | diagnostic_msgs/DiagnosticArray | Controller values, `hardware_id` = Drive1, Drive, Steer1, Lift1, PosFus, PathProc, LadarPosRD, ... |
| `/DI` `/DO` | DiagnosticArray | Digital inputs and outputs, key `NAME \| [bool]` |
| `/NI` `/NO` | DiagnosticArray | Numeric inputs and outputs, key `NAME \| [unit]` |
| `/tf` | geometry_msgs/TransformStamped | site → agv pose, about 100 Hz (skipped; PosFus is used instead) |
| `/site`, `/agv` | visualization_msgs/Marker | Site map (NURBS layout) and vehicle footprint (skipped) |
| `/LDScanLog1..6` | sensor_msgs/LaserScan | Load-detection scanner logs (counted only) |
| `/wifi_metrics` | wifi_msgs/WifiMetrics | ACU radio: state, frequency, RSSI, BSSID, link speed. Rows with `null` are periodic scan placeholders, not dropouts |

## Log levels
`/log` and `/x90` use ROS 1 levels: 1 DEBUG, 2 INFO, 4 WARN, 8 ERROR, 16 FATAL. In practice almost everything is INFO;
DEBUG (1) carries LADARPOS corrections, PATHPROC EventStop and Carriage info. It is **not** a warning level.

## Order methods (MethMngr)
- `MSG0153 Method executing Method : PICK_001 , Step N: <description>`: the step-by-step progress of an order. Step numbers
  are not sequential in time (for example 36 Reach out runs between 43 and 41).
- `MSG0154 Set end of method End of Method : PICK_001` ends a method. `MethMngr:end ... LocationNodeIdx=N` records the
  location node where the load was handled. `MethMngr:begin ... LocationNodeIdx=-1, N` starts the next method.
- Typical PICK sequence seen: sideshift (30–31) → lift to drive-in height (33) → tilt (34) → barcode (35) → drive to load window (40)
  → scan load position (42) → sideshift (43) → **reach out (36)** → drive to load (41) → **lift up load (45)** → wait trajectory break (46)
  → wait for next segment from FleetManager (47) → drive out (49, 50, 56) → **reach in after pick (70)** → centre, tilt, leave (65, 71–76) → end (77).
- Typical DROP sequence seen: same-location lift and drive-out (4, 5) → options (10) → drive to lift-start distance (30, 34) → scan control (40, 41)
  → lift to drive-in height (50) → **reach out (61, 62)** → drive to drop location (64) → tilt (69) → **put load down (67, 68)**
  → tilt unloaded (70) → wait for FleetManager (73) → drive out (74).
- "Same location" in DROP steps 4–5 means the drop target is the location just picked from (a pick-and-return test cycle).
- If the first step seen has a high number and no `MethMngr:begin` came before it, the method was **already running when
  the recording started**. Say so.

## Motion and pose
| Signal | Meaning |
|---|---|
| `Drive1.Velocity.Generator velocity [mm/s]` | **Commanded** speed (setpoint). In a planned stop it ramps down about 100 ms before the actual speed. If it stays high while the actual speed drops, the stop was imposed (safety system, brake, obstacle). |
| `PathProc.Metrics.Distance to stop [mm]` | Distance to the path planner's next stop point. Near 0 at standstill = planned stop. |
| `NI_DriveSpeed` (mm/s) | Measured drive speed, sampled every 10 ms (the stop analysis uses every sample). **[verify]** On the reach truck, **negative = fork side first** (into a location), positive = drive side first |
| `PosFus.Position.Position x/y/phi` | Fused pose in site coordinates (mm, deg) |
| `PathProc.Metrics.Distance to do [mm]` | Remaining distance on the current trajectory. A jump up means a new segment was received |
| `PathProc.Metrics.Trajectory done` | 1 when the current trajectory is finished |
| `DO_OBR1_DriveBrake` / `DI_OBR1_BrakeActive` | Drive brake request / feedback. **[verify]** DriveBrake 1 = brake applied |
| `NI_SteerAngle` | Steer angle (deg) |
| `Traject Break (ActVel:N)` + `EventStop: X Y Phi` | The approach ended at the target (forks in the pallet). **Normal**, not an emergency stop |
| `Location Pos` / `AGV Pos` / `VirtLoadPos` | Target and actual load positions in site mm. These are the **load point**, offset from the PosFus vehicle reference point |

## Mast, reach, load
| Signal / log | Meaning |
|---|---|
| `Lift1.Position.Actual position [mm]` | Fork height |
| `LIFT Lift 0: Movement Start Requested. Target T (Act A)` | Lift move started |
| `Position Check Success/Failed (Act, Sp)` | End-of-move check. `Failed. Retrying move. Attempt n/4` means it stopped outside the window and was retried. One retry is minor; repeated retries suggest hydraulic or settings issues |
| `NI_ReachEnc` (mm) | Reach carriage. **[verify]** ~424 mm = **retracted (in)**, ~0 mm = **extended (out)**. Log `Reach Cmd: ShiftOut/ShiftIn` |
| `NI_SHIFT_FB`, `NI_TILT_FB` | Sideshift and tilt feedback (mm) |
| Pallet pocket scanner (PPS) | `Starting scan Load Profile Scan` / `Scan Position`, then a `>>>>>> ... RESULTS` block: depth/horizontal offset, measured gap and width, valid scans. `PPS CP2_LSL Result` gives pallet block geometry |
| `DO_X90_Loaded` | Tells the safety controller the truck is loaded |
| `Load Type <X> was set` | Load type after pick (for example CP2_LSL) or `Empty` after drop |
| `Load sensor 0: Load Detected/Undetected` | Load presence sensor |
| `Forks-Free sensor` | Distance sensor checking the fork tips are clear. `numeric value modified to 0 ... due to magic value` = sensor returned a sentinel (NI_ForkFreeDist 32764 = no reading). Brief occupied/freed flicker during lift moves was seen without consequence |

## Safety (KAB-SAFE, `/x90` and DI/DO)
- `Safety field has changed to F. Vx: vx Vy: vy`: the active protective field set, switched by speed and direction.
  Observed: 112–115 for one direction and low speeds, 73–75 forward at speed, 79–81 for the return leg into a location.
  Field numbers are configuration-specific; describe the pattern, not a meaning.
- Muting zones: `Rear muting field`, `Wheel blind spot sensors`, `Reach Scanner / Under cabin field`. States: muted,
  no longer muted, infringed, no longer infringed. **Infringed while muted is expected** near racks and pallets.
- `Reach PDM unmuted. Reach pos P, lift height H, PDM comms 1` (KAB-SAFE Debug): reach/PDM muting released.
- DI signals: `DI_MSn_SafeField1/2`, `DI_MSn_WarnField1/2` (Microscan n: 1 = field occupied, **[verify]**), `DI_MSn_ContamWarn/ContamErr`
  (optics contamination: warn = clean soon, err = safety stop), `DI_MSn_DeviceErr`. **[verify]** MS3 was the rear scanner (its
  SafeField1 toggled exactly with the rear-muting infringement).
- `DI_SAF_ESTOP_OK` should stay 1. `DI_OBR1_EmerStopPshd` = 1 means the E-stop button is pressed.
- `DI_SAF_*_MUTED`, `DO_X90_*MuteReq`, `DO_X90_RetractField`, `DO_X90_RearWarnField`: muting requests and states, consistent with the `/x90` text.
- Watchdogs `DI/DO_IO_WATCHDOGn`, `DO_X90_SAFETY_WDn` toggle about every 50 ms. A watchdog that stops toggling is a real fault.
  `DO_WATCHDOG_FSM` and `NI_KBS_Watchdog` were static in the export and are not live heartbeats there.

## Health
- Battery `NI_BATTERY_CORE` / `NI_OBR3_Battery` (%), temperatures `NI_OBR3_*Temp` (°C).
- Localisation: `LadarPosRD` quality (%), used reflectors. `MSG0061 LadarPos correction average data ... Qual q% Corr.Lat/Trans/Phi`
  gives the applied corrections (mm, deg). Quality above about 85% with corrections of a few cm or less is normal.
- Wi-Fi: RSSI around −45 to −60 dBm is good. Link-speed dips are normal. BSSID changes = roaming.

## Known benign patterns (do not report as faults)
- Thousands of `FAILSAFE Drive-out reference distance mode: Enabled/Disabled` lines (summarised by the extractor).
- `GetDetailError: error active: -1` (no error).
- `Traject Break` / `EventStop` at the end of a pick or drop approach.
- Muting-field infringement while muted. `DI_MSn_WarnField2 = 1` static (warning field covering the surroundings).
- `Tilt already on position, skipping move command`.
- `DropBasic: last backline; enabling fork collision detection` (INFO).
- `CAN NANOTEC1 Power state changed to: 4/5`: the PPS actuator powering up and down around scans.
