---
name: robot-logs
description: Pull and analyze BIOBUZZ flight-recorder telemetry from the robot (loop CSV, events, config). Use when someone asks for logs, telemetry, "how did that run go", or reports a problem from a run.
---

# Robot logs

1. `python3 tools/deploy/auto_deploy.py logs` (wireless; laptop offline ~1 min). New files land in `logs/hub/`.
2. `python3 -I tools/log_summary.py --list` shows every run (time, OpMode, duration, code version, tune tag,
   warnings). Pick the run that matches the test the programmer describes, not just the newest. Ask if unclear.
3. Match it to code with `logs/deploy_history.jsonl` (the deploy just before the log's timestamp).
4. Start with `python3 -I tools/log_summary.py <loop.csv> --events --config` (never read a raw CSV;
   the tool gate blocks it). Narrow with `--cols`, `--from/--to`, `--rows`. Then go deeper:
   `python3 -I tools/analyze_turret_log.py <loop.csv>` for turret/vision/odometry-fusion runs;
   `tools/analyze_odometry_log.py` for calibration; otherwise a throwaway stdlib-`csv` script in a temp folder.
5. Check the config (which values actually ran) and events (exceptions, limits, stalls, BAD_READ) from that output.
6. Report with numbers: file, duration, rows, columns, values over time windows. Put them next to what the
   programmer observed. State what the log can't tell you.
