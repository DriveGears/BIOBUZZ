# Simple and advanced robot pose viewer

Programmer: Edward. Python 3.10+ with Tkinter; no third-party Python packages.
This tool reads telemetry/logs only. It cannot command motors or enable fusion.

## Start here

### Open a CSV without typing a command

- **Restart the viewer once** to load these new controls. Click **Open CSV / Ctrl+O**, or on
  Windows drag ONE saved loop CSV from Explorer onto the open viewer window. It switches to
  replay with its matching config, timeline, speed controls and companion shot-notes path.
- Indexing runs in the background. A bad/non-CSV recording leaves your current source open;
  dropping several files asks you to choose one. Switching resets old trails/pose/RPM state
  and stops the old live reader, so live packets cannot mix with replay. An unfinished shot
  outcome prompts before switching. Saved CSV/config/notes are never rewritten.
- **Live robot** returns to the configured host/port. Reopening a CSV needs no robot connection.
- Native Windows drop uses the standard library and
  [WM_DROPFILES](https://learn.microsoft.com/en-us/windows/win32/shell/wm-dropfiles) /
  [DragQueryFileW](https://learn.microsoft.com/en-us/windows/win32/api/shellapi/nf-shellapi-dragqueryfilew).
  If Windows blocks dropping (for example differing process elevation), use Open CSV.
  Other platforms retain Open CSV/Ctrl+O; no extra Python package is required.

### Windows shortcut / taskbar

Created locally: **BIOBUZZ Pose Viewer.lnk** in the project root. Double-click it to open
Advanced mode without a console, then drop a CSV into the window. You can also drop a CSV
onto the shortcut to launch a new replay instance. This shortcut is per-laptop and ignored
by Git; it does not install anything or change file associations.

To recreate on another laptop, from the project terminal:

```powershell
powershell -File tools/create_pose_viewer_shortcut.ps1
```

Use `-Pythonw "C:\path\to\pythonw.exe"` for a particular interpreter or `-Force` to replace
the existing shortcut. It requires Python with Tkinter, not just a broken Store alias.

Right-click the shortcut -> **Show more options -> Pin to taskbar**, if Windows offers it.
Pin the shortcut, not pythonw.exe alone: the script arguments matter. Verify the pinned item
reopens BIOBUZZ before relying on it; pinning itself is a manual Windows action and has NOT
been verified automatically. If your Windows menu does not offer pinning, use the same
double-click shortcut meanwhile. No taskbar/Start-menu changes were made automatically.

The CSV parser accepts an optional positional filename, so this also works:

```powershell
python tools/live_pose_view.py --mode advanced "C:\path with spaces\run_loop.csv"
```

### Terminal commands

From the BIOBUZZ project terminal:

```powershell
python tools/live_pose_view.py
python tools/live_pose_view.py --mode advanced
```

Live mode requires robot Wi-Fi `20261-RC` and an OFFICIAL RED/BLUE TeleOp or
`RED Solo Moving Shot Test` running. See the [solo operator guide](SOLO_MOVING_SHOT_TEST.md)
for normal red controls plus one-button out-and-back paths and trial logging. The new mode also
publishes trial IDs/recorder clock; replay reads its feed and raw coasting-RPM columns.
Default Dashboard WebSocket address is `192.168.43.1:8000`; override with `--host`/`--port`.
Dashboard's browser page is separate: `http://192.168.43.1:8080/dash`.
Do not move the robot solely because a GUI has connected. Keep shooter/feeders OFF for localization checks.

The reader uses bounded 5-second connection/handshake/message reads. If no nonempty telemetry
packet arrives for 5 seconds, including a status-only stream, it closes the connection and
retries after 1 second. Pings/fragmented messages do not disable the deadline. This is laptop-side
recovery, not a robot command or a guarantee that Wi-Fi will recover. The old snapshot remains
stale until an actual new telemetry packet arrives. Offline fake-socket tests pass; live Wi-Fi
recovery still needs a robot test.

Replay requires no robot connection:

```powershell
python tools/live_pose_view.py --mode advanced --log "C:\Users\edwar\Downloads\20261219_171014_teleop_loop.csv"
```

- Switch Simple/Advanced using the radio buttons, without restarting.
- The map legend stays visible: the three pose colors in both modes, plus turret arrows,
  target line and tag markers in Advanced. The right panel groups summary/safety, turret,
  prediction/motion, shooter/range, tags/HIVEs and localization with aligned labels/values.
  Faults and RPM overshoot are red; warnings are amber; missing guard fields stay UNKNOWN,
  never silently CLEAR. An equivalent-turn wrap alone is informational, not a fault.
- Replay Pause/Resume or Space freezes/resumes the recording, not the robot.
- Advanced replay has a time slider. Drag it to pause and inspect any point, then press Resume.
  It shows CSV seconds (matching log analysis) and elapsed/run duration. Seeking rebuilds the
  last eight recorded seconds of trails; future dots are removed when you go backward.
- Choose replay speed beside the slider: 0.25x, 0.5x, 1x, 2x, 5x or 10x. Speed changes do not
  jump the timestamp; changing speed while paused keeps it paused. At the end, Replay restarts.
  Live telemetry has no rewind/speed controls; record and open the saved CSV to review it.
- Clear trails removes displayed history only; it never deletes log files.
- `--speed 0.5` sets the initial replay speed; speed must be finite and positive.
- Matching `*_config.txt` loads automatically; `--config` selects another file.
- If encoder calibration is missing, the viewer warns that 2.10 ticks/degree is assumed.
  Use `--ticks-per-degree 1.77` only for a recording/robot actually calibrated that way.
  An explicit live calibration value takes precedence over this fallback.

New shared turret recordings include tur_range_* comparison columns in any OpMode using
turret.logTo; Advanced replay reads these as well as the earlier solo test_range_* names.
Active RPM range is still opt-in only in the solo test until competition feed guards are
approved. Official live packets that do not publish range-trial fields show UNKNOWN, not
invented values. Range mode/estimate/selected/age/reason also accompany saved shot snapshots.

## Shot notes: record the result, not just the telemetry

Click **Shot notes** in either Simple or Advanced mode. This opens a separate operator window
with Hit, Too far left/right, Too low/high, Short, Long, No exit/misfeed and Unclear buttons.
Each action immediately appends/flushed-syncs a JSONL record on the LAPTOP. It never edits the
active robot CSV or writes to the Control Hub. Use an observer for live clicks; do not try to
drive and operate the laptop simultaneously. You can also annotate a replay afterward.

The note window now polls a prominent health label every 0.5 seconds: green fresh/CSV clock,
red STALE/NO TELEMETRY, or red snapshot-read error. Live is stale after 1 second without a new
snapshot. Saving observations remains allowed while stale; affected history rows say
`NO FRESH SNAPSHOT`. A fresh release mark retains its original snapshot even if its later
outcome click is stale. Reconnection never rewrites earlier notes or resets a pending mark.
Fresh means newly received/displayed telemetry, not a synchronized ball-exit measurement.

1. Fill **Trial/settings** with the actual Dashboard values, e.g. `flight=600, FF=0.12`.
   Initial `*_config.txt` values do not capture every later Dashboard edit.
2. Fill motion/speed and physical range; distinguish `chassis forward, toward CELL, turret rear`
   from just `forward`. Enter the ball/burst label manually, e.g. `1/3`, then `2/3`, then `3/3`.
3. Left/right defaults to **standing behind the shooter, looking toward the target**. Select
   camera/observer view when appropriate; describe the observer location in the extra note.
4. Optionally click **Mark release (estimate)** when the ball leaves; after impact select its
   outcome. The outcome retains that marked time/snapshot and also saves the later observation.
   Resolve that mark before marking the next ball. A manual mark is still an estimate, not a sensor.
5. Without a release mark, a live result click is labeled **observation-only, not ball exit**.
   In replay, pause/seek to the shot before clicking; it saves the selected CSV time and the
   actual displayed telemetry sample time separately. Click once per observed ball; choose
   Unclear if you cannot distinguish balls in a burst rather than inventing individual results.
6. **Undo last saved action** appends a correction; nothing is erased. It only undoes actions
   made in this viewer session. Recent outcomes exclude voided results; reopening preserves notes.

Default destinations:

- Replay: `<run>_shots.jsonl` beside `<run>_loop.csv`, automatically paired by name.
- Live: `logs/shot_notes/<UTC timestamp>_live_shots.jsonl` in this project. The annotation window
  shows a selectable full path. Start a fresh viewer per OpMode run, or clearly identify runs
  in Trial/settings, because the current live packet does not identify the robot log session.
- Override with `--notes logs/shot_notes/my_run_shots.jsonl`. Only `.jsonl` is accepted; raw
  CSV/config/events files are refused. Existing malformed or externally modified notes are
  preserved and rejected, not silently overwritten. Do not share one notes file between viewers.

**Important live-clock limitation:** current TeleOp packets do not publish FlightRecorder's
session/time. Live notes therefore include UTC/laptop-monotonic click time, stream age, endpoint,
context and available turret/RPM/pose snapshots, but leave `csv_t_ms` null. They are NOT claimed
to be exactly aligned with robot CSV time. No fresh telemetry is explicitly flagged. Send the
notes file AND robot CSV/config/events; snapshots, sequence/context and video can help alignment.
For precise timing, annotate the saved replay/video or add lead-approved recorder time/session
telemetry later. The viewer already accepts optional `viewer.log_t_ms` but that field is NOT
currently published; it would timestamp a telemetry sample, still not detect a ball exit.

Future approved robot builds include `shooter.shot_distance_in` and `shooter.shot_rpm` in the
run-start config. Replay notes preserve those recorded arrays when present; old configs/live
packets without them do not acquire invented table values. Still write the actual trial settings
and any later edits in the operator context.

The JSONL schema records `mark`, `outcome` and `void` events with unique IDs, source/session,
saved UTC, timing classification, anchors/snapshots and operator context. To interpret it, exclude
events targeted by `void`; `ShotJournal.active_events` does this. A marked outcome shares its
mark's shot ID; a separate result click without a pending mark creates a new observation ID.
These IDs/labels are operator observations, not automatic shot counts. Preserve the whole file
so corrections remain auditable. Merely opening the notes window does not create a file.

## What the modes mean

Simple mode preserves white raw odometry, pink vision and green fused poses, with recent trails.
CSV replay now prefers `odo_raw_x_in`/`odo_raw_y_in`; older CSVs without them are labeled because
their `odo_x_in`/`odo_y_in` might already include applied corrections.
Green is still shown when pose fusion is OFF: it is the calculated shadow estimate, not proof of
application or accuracy. The footer distinguishes applied/shadow/unknown when that field exists.

Both modes include an actual/target flywheel RPM bar: percentage = actual RPM / target RPM x 100.
The white marker is 100%; the bar extends to 120% (the text still shows the full percentage above
that). Red means actual RPM is ABOVE target, not that a ball missed high; amber means not reported
ready, green means reported ready without overshoot. Even a small RPM overshoot turns red.
Missing values, a known disabled shooter or a nonpositive target do not produce a false percentage;
stale live data is labeled STALE. Feed ON/OFF is the transfer command, not a ball sensor.
An RPM dip during feeding helps locate possible shots, but dips can also be mechanical load or
spin-up: neither the bar nor feed command confirms a ball exited or counts balls.

Advanced adds:

| Display | Meaning |
|---|---|
| Cyan arrow | Actual turret orientation from encoder plus chassis heading |
| Orange arrow | Reachable commanded turret orientation, including whatever leads the controller actually applied |
| Purple dashed line/circle | Saved CELL field target; not a predicted future robot position |
| Yellow mapped tag | A visible HIVE tag (IDs 30-45) |
| Green mapped tag | Tag in the active vision/landmark aim-correction source; not necessarily a tag used for global pose estimation |
| Purple tag outline | Selected shooting CELL cluster |
| Hollow tag with `?` | HIVE state unknown; shown ONCE at a layout-only midpoint, not a measured/estimated tag position |
| Right-hand details | Aim source, tag roles, inferred HIVE states, encoder/target/error, calculated lead, motion, range freeze, RPM and protection flags |

The map mirrors Java `HiveTagMap` for our practice-field orientation. It is NOT surveyed ground
truth; the far-side layout and physical HIVE setup must still be verified. Red/blue near/far UP/DOWN
labels are the code's INFERRED states, not independent observations. Hovering is not required:
the scrollable detail panel lists the IDs and states.

Why two tag groups on blue? In the current practice map the blue near CELL has IDs 42-45 and
the blue far CELL has 38-41. Those are distinct groups, not duplicates. Previously an UNKNOWN
HIVE state drew each ID twice (its two possible raised/lowered locations), which looked like
extra tag sets. It now draws each ID once, hollow with `?`, until the recorded state is known.
Red uses 30-33 near and 34-37 far. Check the physical layout before trusting these map positions.

Encoder angles use `heading - ticks / (ticks_per_degree * aim_direction_sign)`.
CSV control arrows use `tur_control_target_ticks`, not the unclamped request. A manual-mode
frame does not display an active command arrow. The actual arrow is an encoder estimate,
not an independent measurement of belt slip or wire interference. Pivot offsets are used when
available; otherwise a warning says rays originate at the robot reference point.

The lead readout is the CALCULATED total/flight lead. Some fallback states can deliberately omit
lead; the orange control arrow is authoritative for what was commanded. Its difference from the
saved-target line can also include visual corrections, so it is not a standalone measurement of
flight compensation. No simulated ball trajectory or invented flight time is drawn.

## Live versus replay availability

Existing recordings already contain masks, aim-source, HIVE-state and flight-lead fields, so
advanced replay works without a robot upload. Older/incomplete recordings show UNKNOWN.

The current OFFICIAL TeleOp live packet provides poses, actual/control turret ticks, saved target,
combined lead, range and RPM, but not all masks/HIVE states/calibration/source fields. Advanced
live mode displays the available subset and explicitly labels missing details. It does not infer
missing tags from the selected ID or assume the HIVE is raised. After a live telemetry outage,
active aiming overlays are suspended rather than presented as fresh.

**Full live details need a lead-approved telemetry-only addition to the protected
`biobuzzTeleop.java`; that file has not been changed for this viewer implementation.**
The viewer understands these optional numeric packet keys:

| Packet keys | Meaning |
|---|---|
| `viewer.visible_tag_mask`, `viewer.selected_tag_mask` | Bits ID-30 for the 16 HIVE tags |
| `viewer.aim_source` | Enum MANUAL=0, VISION=1, LANDMARK=2, ODOMETRY=3, HOLD=4, FAULT=5 |
| `viewer.auto_aim`, `viewer.target_wrapped`, `viewer.stall_hold` | Current auto/guard state, numeric 0/1 |
| `viewer.red_hive_state`, `viewer.blue_hive_state` | Near up=1, far up=0, unknown=-1 |
| `viewer.fusion_applied`, `viewer.shot_lead_deg` | Actual application flag and calculated flight component |
| `viewer.ticks_per_degree`, `viewer.aim_direction_sign` | Live encoder calibration |
| `viewer.pivot_forward_in`, `viewer.pivot_left_in` | Turret pivot relative to odometry reference |
| `viewer.aim_x_in`, `viewer.aim_y_in` | Corrected pose used by aiming, distinct from raw white pose |
| `viewer.heading_rate_deg_s`, `viewer.vision_spread_in` | Robot turn rate and per-tag pose spread |
| `viewer.shooter_enabled` | Optional shooter enabled flag (0/1); existing RPM/ready/feed fields already drive the bar |
| `viewer.field_velocity_x_in_s`, `viewer.field_velocity_y_in_s`, `viewer.velocity_frame_rotated`, `viewer.odometry_rate_valid` | Optional raw field velocity / conversion / validity fields; the current live publisher does not supply them |

Do not change robot behavior or add polling threads to obtain these display-only fields.
Existing numeric packet keys and CSV column names remain unchanged.

## Robot log retention and cleanup

`FlightRecorder` automatically retains about **40 sessions**, pruning old CSV/config/events
triples when a new session starts. It is a session-count limit, not a byte quota; long recordings
can still consume significant space, and orphan files are not necessarily removed.

It is okay to delete older ROBOT copies **after** copying and checking all three matching files:
`*_loop.csv`, `*_config.txt`, `*_events.log`. Keep the before/after wire-rubbing evidence, HIVE
state tests and successful tuning baselines on the laptop. Never delete an active recording.
STOP the OpMode first. Delete only confirmed backed-up sessions in
`/sdcard/FIRST/biobuzz_logs/`, not the whole FIRST directory. No files are deleted by this viewer.

Existing retrieval options:

```powershell
python tools/deploy/auto_deploy.py logs
```

The deploy tool may switch Wi-Fi. Alternatively, with the configured Android SDK/ADB connection:

```powershell
adb pull /sdcard/FIRST/biobuzz_logs/. ./logs/hub/
adb shell df -h /sdcard
```

Verify copied runs open and include matching config/events before selecting robot files for deletion.
Raw logs stay out of Git; commit concise findings instead. No robot cleanup is performed automatically.

## Next tuning action

**Current checklist:** see the [branch handoff](../docs/handoff/nikitaartsim-turret-tune.md)
and [December 20 report](TUNING_REPORT_2026-12-20.md). Recorded v46 uses **400 ms** and table
35/55/75 inches -> 3000/2975/3050 RPM. Preserve those and P/D/FF. Edward reports Full 3D now
ON; verify saved settings and raised-CELL selection in a fresh empty-path run before further
lead tuning. Saved-target/landmark drift and guarded feeding/recovery remain open. Keep global
pose fusion OFF. Edward requests a follow-up unfinished robot-code snapshot with known test/
protected-limit failures retained; it is not approved for merge or deployment. A Git push is
not a robot upload. **IMPORTANT: celebrate** the moving-shot milestone.

### Velocity-fix background (historical v44)

Profile `v44-field-velocity-frame` now rotates Pinpoint field X/Y velocities into robot-forward/left
using current heading. Reanalysis of the saved `20261219_171014_teleop` run strongly favors field-relative inputs:
179 moving/low-turn-rate windows give median velocity-vector mismatch about 2.1 in/s against
field-position derivatives, versus 32.2 in/s against robot-frame derivatives. This is old-log
evidence of a likely code bug, not a fresh test proving the reported rear-facing failure.
The conversion has now been patched locally with eight new Java regression tests; it still needs
shooter-OFF front/rear tracking validation at different chassis headings before gain/flight tuning.
All 85 Java tests (zero failures/errors/skips) and the debug APK build pass with the latest
source limits -160/750; neither establishes physical accuracy or fixes oscillation.
The protected baseline is still -270/690. Edward
subsequently confirmed +750 is mechanically checked; Nikita's approval to update the protected
baseline remains separate/unconfirmed. The old +716 source comment is historical, not the new
clearance evidence. No upload/push occurred and no baseline was changed.

New CSV fields `odo_field_vx/vy` retain driver field velocities, `odo_vfwd/vleft` hold converted
body velocities, `odo_velocity_frame_rotated=1` identifies conversion and `odo_rate_valid=1`
identifies valid rates. The Advanced motion section and shot snapshots include them; old/live
packets without them stay UNKNOWN, not implicitly converted. Config records
`turret.ODOMETRY_FIELD_VELOCITY_CONVERSION_ENABLED`; setting false is the old-behavior rollback,
not a recommendation to shoot with a known frame error.

Recheck turret zero and safe min/max after the rebuild/wire issue; limits remain Java constants
and were NOT retuned automatically. Limelight Full 3D is unrelated to the velocity rotation.
Check it only if camera-space roll/raised-CELL selection is unavailable or wrong: this branch's
CELL selector consumes that 3D roll, whereas its absolute-pose estimator uses 2D angles and Java
camera/HIVE geometry. Correct selection already working means no configuration change needed.

A further instantaneous kinematics check on the same 179 windows (chassis headings about
82.7-115.2 degrees) compares translation bearing-rate predictions against central raw-position
derivatives: median mismatch **21.21 deg/s with current velocity interpretation, 1.72 deg/s after
field-to-body rotation**. This makes a focused patch worth trying before tuning around the error.
It is NOT a full controller replay, a scored-shot test or proof of a +/-180 wrapping fault.

Flight time is NOT the only setting needed for all moving shots. After the coordinate issue and
rear-facing tracking are resolved, with wire clearance and healthy
fixed-RPM holding verified, follow the current 600/450 comparison on the same path,
then multi-ball recovery/feed pacing, turning tracking, approach/retreat range updates and combined
motion. Use one value change at a time. Keep P/D and protections unchanged unless data identifies
their problem. Keep applied pose fusion OFF while resolving camera geometry, HIVE-state/map,
starting-frame and trust/reset issues; a visually attractive green trail is not validation.

## Tests

```powershell
python -I tools/test_pose_view_data.py
python -I tools/test_shot_notes.py
python -I tools/test_live_pose_source.py
```

Tests cover raw/corrected pose separation, tag masks and active-source roles, missing/invalid
fields, encoder angle/sign, pivot transforms, HIVE geometry/state conventions and config loading.
They also cover RPM percentage/states, single uncertain tag positions, indexed CSV random access,
pause/seek/speed timing and removal of future trail points after a backward seek.
Styled telemetry tests check grouping, existing live motor/range mappings, red overshoot/faults
and the distinction between unknown guards and inactive ones.
Shot-note tests cover append-only persistence, raw-log protection, timing provenance, delayed
outcomes, corrections, malformed files, external changes and failed-write handling.
They do not establish live connectivity, correct field geometry or robot shooting accuracy.
Connection tests also cover silence/status-only timeouts, handshake cleanup, fragmented/ping
messages, reconnect and fresh timestamps, malformed packets, stale-note banners and table capture.
