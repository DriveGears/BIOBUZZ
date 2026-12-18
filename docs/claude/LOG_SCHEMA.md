# Log schema: what a robot run leaves behind

One run = one OpMode from INIT to STOP. All its files share one name stem, the **run id**:
`<YYYYMMDD>_<HHMMSS>_<short_name>` (e.g. `20261215_163012_shooter_rpm_test`). How to record and
how to read logs: [TELEMETRY.md](TELEMETRY.md). This file says what each file must contain.

| File | Holds | Written by | Claude reads it with |
|---|---|---|---|
| `<run>_config.txt` | every tunable as `subsystem.key=value`, `build.*`, `opmode`, `test_id`, `programmer` | FlightRecorder, at start | `log_summary.py --config` |
| `<run>_loop.csv` | one row per loop, one column per value | FlightRecorder, every loop | `log_summary.py` (never raw) |
| `<run>_events.log` | things that happen once | FlightRecorder, when they happen | `log_summary.py --events <tag>` |
| `<run>_manifest.json` | the run in one record: who, what, which code, how it ended | `tools/logs/run_index.py`, after pulling | read directly (small) |
| `logs/runs.jsonl` | one manifest per line, every run | `tools/logs/run_index.py` | `run_index.py --find` (never raw) |
| `proofs/<date>_<test>.json` | pass/fail per acceptance criterion | `tools/verify/proof.py --write` | read directly; committed |

`logs/` is git-ignored. Proofs are committed; they name the run and commit instead of copying data.

## Config (`_config.txt`)

- First lines (automatic): `build.commit`, `build.branch`, `build.dirty`.
- Every subsystem's `configSnapshot()`: keys `subsystem.lower_snake` (`shooter.kp`), plus its
  version tag (`turret.tune_version`).
- The OpMode adds `opmode` (class name). For a planned test it also adds `test_id` and
  `programmer`, so the run links to its test plan and proof:
  `config.put("test_id", TEST_ID); config.put("programmer", PROGRAMMER);` (two `public static
  String` fields on the test OpMode, set from FTC Dashboard before INIT).

## Loop table (`_loop.csv`)

- Column 1 is time in ms. Then `op_` loop columns (`op_dt_ms`), then each subsystem's columns.
- Names: `snake_case`, subsystem prefix, unit suffix. Prefixes: `shoot_` `tur_` `vis_` `odo_`
  `op_` `test_` `auto_`, and for new system-layer code `drv_` `loc_` `cmd_` `ind_` `sys_`.
  Units: `_ms` `_s` `_in` `_deg` `_rad` `_rpm` `_tps` `_v` `_a` `_power` `_ticks` `_pct` `_micro`.
- Every column on every row (`Double.NaN` when not available yet): the first row fixes the set.
- Booleans with `put(key, boolean)`.
- **Declare columns once** as `Column` constants in the class that owns them (R-022):
  `static final Column RPM = Column.num("shoot_rpm", "rpm", "measured flywheel speed");` then
  `RPM.put(rec, actualRpm);` in `logTo()`. One owner per column. Existing string keys move to
  `Column` one subsystem at a time, never in the same commit as a behaviour change.
- The full list is generated, never written by hand:
  `python3 -I tools/logs/log_columns.py --write` → `docs/claude/LOG_COLUMNS.md` (not committed);
  `--check` fails on duplicates and bad names. Read that page to know what a log contains.

## Events (`_events.log`)

One line per event: time, then an UPPER_SNAKE tag, then `key=value` pairs. New code adds a level
after the time (R-105): `INFO`, `WARN` (unexpected but handled) or `FAULT` (a safety action
fired, or the mechanism stopped). Standard tags, so tools can count them:

| Tag | When | Typical fields |
|---|---|---|
| `RECORDER_START` | recorder opened (automatic) | code version, `tune=` |
| `STATE` | a subsystem changes mode | `sub= from= to=` |
| `TARGET` | a setpoint changes | `sub= old= new=` |
| `LIMIT_HIT` | a soft limit or cap stopped motion | `sub= limit= value=` |
| `STALL` | the stall guard fired | `sub= ms=` |
| `TIMEOUT` | an auto step gave up | `step= ms=` |
| `CMD_START` / `CMD_END` | a command across subsystems | `cmd= result=` |
| `EXCEPTION` | caught exception (`rec.exception(where, t)`) | `where=` |

Existing tags (`SHOOTER_PIDF …`) stay; add new ones here before using them.

## Manifest (`_manifest.json`)

Built by `python3 -I tools/logs/run_index.py` from the three files above (run it after
`auto_deploy.py logs`). Fields: `schema`, `run_id`, `opmode`, `start`, `duration_s`, `rows`,
`loop_ms` (p50, p95), `build` (branch, commit, dirty), `versions`, `programmer`, `test_id`,
`battery_v` (start, end, min), `end` (`clean`, `truncated`, `exception`), `events` (counts of
WARN/FAULT/EXCEPTION/STALL/LIMIT), `columns`. A change to this shape bumps `schema`.

Find runs without reading files: `run_index.py --find shooter`, `--since 2026-12-15`,
`--problems` (ended badly or logged warnings).
