# Telemetry — always included, always used

BIOBUZZ tunes from data, not from memory or guesses. There are two telemetry channels and
**both are required**:

| Channel | What | Where |
|---|---|---|
| Driver Station telemetry | Live status for the person at the robot | `telemetry.addData(...)` on the DS screen (and FTC Dashboard) |
| Flight recorder | Full numeric record of every loop, for analysis | `/sdcard/FIRST/biobuzz_logs/` on the Control Hub → mirrored to `logs/hub/` |

## Rules for code you write

1. **Every OpMode records.** Competition TeleOp, every Autonomous, and every test OpMode:
   ```java
   FlightRecorder rec = FlightRecorder.start("short_name");      // e.g. "teleop", "auto_2tip_red", "shooter_rpm_test"
   java.util.Map<String, String> config = turretSubsystem.configSnapshot();
   config.putAll(shooter.configSnapshot());
   config.put("opmode", "ClassName");
   rec.writeConfig(config);
   turret.setRecorder(rec);                                       // subsystems that emit events
   try {
       while (opModeIsActive()) {
           robot.beginLoop();
           ...
           turret.logTo(rec);
           shooter.logTo(rec);
           rec.put("test_whatever", value);                      // OpMode-specific columns
           rec.endRow();                                          // exactly once per loop
       }
   } finally {
       turret.stop(); shooter.stop();
       rec.close();                                               // always, so files are complete
   }
   ```
   For iterative `OpMode` classes (autos): start in `init()`, `logTo` + `endRow` in `loop()`,
   `close()` in `stop()`.
   *Known gap:* the current Autonomous classes (`TwoTipAuto`, `TwoOneAuto`, `ThreeTipAuto`, …)
   do not record yet. When you touch one, add the recorder (columns: pose x/y/heading, path
   step name/index, step elapsed ms, shotSkipped, driveStalled, plus `turret.logTo` and
   `shooter.logTo`).
2. **New behaviour = new columns.** Any new state, mode, or computed value in a subsystem goes
   into its `logTo(FlightRecorder)`; any new tunable goes into its `configSnapshot()`.
   - Column names: `snake_case` with the subsystem prefix: `shoot_`, `tur_`, `vis_`, `odo_`,
     `op_` (loop timing), `test_` (test-OpMode-only), `auto_` (autonomous).
   - Units in the name: `_ms`, `_in`, `_deg`, `_rpm`, `_tps`, `_v`, `_power`.
   - Config keys: `subsystem.lower_snake` (e.g. `shooter.kp`).
   - Booleans via `rec.put(key, boolean)`. Tiny gains also as `*_micro` (×1e6) so CSV rounding
     doesn't hide them.
   - The column set is fixed by the **first row**: put every column on every loop (use
     `Double.NaN` when a value doesn't exist yet), or later keys are dropped.
3. **Events for things that happen once**: `rec.event("SHOOTER_PIDF ...")`, state transitions,
   target changes, limits hit, exceptions (`rec.exception("where", t)`). UPPER_SNAKE tag first,
   then `key=value` pairs.
4. **Code version is automatic.** Every build stamps its git branch/commit (`BuildInfo`); every
   `_config.txt` starts with `build.commit`/`build.branch`/`build.dirty`, `RECORDER_START` logs it, and
   `rec.getStatus()` (the DS `Log` line) ends with `code <branch>@<commit>`. Always check `build.commit`
   when matching a log to code. **Subsystem version tag:** when you change a subsystem's behaviour, bump its version string (e.g.
   `turretSubsystem.TUNE_VERSION = "clean-v34-<what-changed>"`) and make sure it's in the
   config snapshot. Then every log says which code produced it.
5. **Driver Station screen**, every OpMode:
   - During INIT: what the OpMode is, its controls (one `addLine` per control group), and
     readiness checks (e.g. `Limelight Pipeline`).
   - While running: the few values the tester must watch for this test, plus
     `telemetry.addData("Log", rec.getStatus())` so they can see recording is working.
   - `telemetry.setMsTransmissionInterval(100);` Format numbers (`"%.0f"`, `"%.3f"`).
6. Never let logging crash the robot. `FlightRecorder` never throws — keep it that way.

## Rules for how you work

- What each log file must contain (manifest, columns, event tags): [LOG_SCHEMA.md](LOG_SCHEMA.md).
  After pulling logs, `python3 -I tools/logs/run_index.py` builds the run index; find runs with `--find`.
- **Before answering "how did it go?" or diagnosing a problem, get the logs.** Run
  `python3 tools/deploy/auto_deploy.py logs` (wireless; the deploy tool also saves new logs
  automatically on every upload). Find the right run with `python3 -I tools/log_summary.py --list` (time, OpMode, code version, warnings)
  and match it to code with `logs/deploy_history.jsonl`.
- **Analyze, then quote numbers.** Never read a raw CSV or logcat into the chat (thousands of
  rows; the tool gate blocks it). Start with the summary, then use the analyzers when they apply:
  - `python3 -I tools/log_summary.py logs/hub/<run>_loop.csv --events --config` (min/p50/max per
    column; `--cols`, `--from/--to` seconds, `--rows N` for a short table)
  - `python3 -I tools/analyze_turret_log.py logs/hub/<stamp>_<name>_loop.csv`
  - `python3 -I tools/analyze_odometry_log.py logs/hub/<run files> --truth ...` (see `tools/ODOMETRY_CALIBRATION.md`)
  - Otherwise write a small throwaway Python/pandas-free script (stdlib `csv`) in a temp
    folder. Don't commit one-off scripts; do commit a reusable analyzer to `tools/`.
- Every finding states: run file, duration, row count, the columns used, and the actual
  values (e.g. "settled 3027.9 RPM at a 3000 target over 7–10 s"). Also check `*_events.log`
  for exceptions/limits and `*_config.txt` to confirm which settings actually ran.
- Read the **programmer's observations together with the log**. If they disagree (e.g. "it
  was shooting high" but RPM was on target), say so and investigate both.
- Be honest about limits: a log without shooter-on samples can't validate shooter gains; a
  simulated/replayed check is not a robot test.
- Results go into the session's tuning report (see TESTING.md), with the numbers.
