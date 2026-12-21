# Testing conventions

How BIOBUZZ tests (taken from `tools/TUNING_REPORT_2026-12-11.md` and
`tools/ODOMETRY_CALIBRATION.md`; read those for worked examples).

## Principles

1. **One change at a time.** Write down the current value (it goes in the report and the
   commit message), change one thing, test, keep or roll back. When two things were changed
   together and the result was bad (e.g. `clean-v34-breakaway-retune`), you can't tell which
   caused it: roll back both and retest separately.
2. **Isolate the mechanism.** Use the test OpMode for that mechanism, with everything else
   off: turret tests with the shooter off; shooter tests stationary, aiming manually.
3. **Stationary first, then motion.** E.g. turret: 5 s still → small corrections → slow
   turns → fast turns → reversals → stops.
4. **Verify the basics before tuning gains:** encoder zero/limits, gearing
   (`TICKS_PER_DEGREE`), camera geometry and pipeline (`OK: pipeline 1`), that actual RPM can
   hold the target.
5. **Step sizes the team uses:** shooter RPM 25; shooter F 0.000005; shooter P 0.0001;
   recovery boost 0.02; turret stiction 0.005; lookahead 10 ms; aim scale 0.005.
6. **Battery matters.** Note battery voltage (`shoot_batt_v`) and repeat key tests at another
   charge level before calling a value final.
7. **Compile, simulation, and log-replay checks are not robot validation.** Say which kind
   of evidence you have.
8. **Competition defaults change last.** Experiment with Dashboard live values or test-OpMode
   copies; copy into `DEFAULT_*` / competition code only after a passing robot test, in its
   own commit that cites the log.

## Automated tests (no robot needed)

`TeamCode/src/test/java/...` holds JUnit tests for logic that doesn't need hardware: the shooter
distance→RPM table, the turret motor controller, turret limits and angle math. Run
`./gradlew -q :TeamCode:testDebugUnitTest` (GitHub runs them on every push; a PR can't merge if one fails).
- Changing a table, a controller, or math → add/update a test in the same commit.
- New pure logic → write it so it can be tested (a static method or a small class with no hardware,
  like `TurretPositionController`).
- A failing test means stop and look: either the change broke something, or the rule changed and
  the test needs updating with a reason in the commit message. Never delete a test to get green.
- Automated tests check the code's logic; only a robot test with telemetry proves robot behaviour.

## Test OpModes (Driver Station → group "Testing")

| OpMode | Use for |
|---|---|
| `Shooter RPM Tester` | Shooter PIDF, RPM table. LT toggle flywheel, D-pad ↑/↓ ±25 RPM, hold A feed, D-pad ←/→ transfer ±100 RPM, X/Y red/blue tags |
| `biobuzz turret testing teleop` | Turret aim, vision, odometry fusion (D-pad UP toggles fusion; X selects aim scale, LB/RB adjust) |
| `ODO CALIBRATION` (currently `@Disabled`) | Odometry scale/offsets; Y next test, A start, B end, X re-zero; see `tools/ODOMETRY_CALIBRATION.md` |
| Competition TeleOp (`OFFICIAL RED/BLUE TeleOp`) | Final check after tuning: full system, competition feed rate |

Need a new experiment? Add a new test OpMode in `opmodes/testing/` (copy the
`ShooterRpmTester` structure: INIT screen with controls, recorder, `try/finally`), rather
than adding test buttons to competition code.

## Running a test with a teammate

1. **Plan** (tell them before uploading): goal, the one thing that changed, OpMode, exact
   steps, what to watch on the DS, expected result, how long to run, safety notes, a `test_id`
   and the acceptance criteria it must pass ([VERIFICATION.md](VERIFICATION.md)).
2. **Upload** (DEPLOY.md).
3. They run it and **stop with the STOP button** (so log files close cleanly).
4. **Feedback + logs** (FEEDBACK.md): their observations, then
   `python3 tools/deploy/auto_deploy.py logs`, analyze, compare.
5. **Decide**: run `tools/verify/proof.py` (VERIFICATION.md), then keep (commit the proof file
   with the change), adjust one step and repeat, or roll back (`git revert`).
6. **Report**: update today's report (below).

## Tuning reports

One per session day: `tools/TUNING_REPORT_<YYYY-MM-DD>.md` (append if it already exists).
Each test gets a section:

```markdown
## <HH:MM> <mechanism> — <what was tested>   (Programmer: <name>)

Code: <branch>@<commit>, <subsystem> version <TUNE_VERSION>
Changed: <setting> <old> → <new>   (rollback: set back to <old>)
OpMode / procedure: ...
Log: logs/hub/<stamp>_<name>_loop.csv (<duration> s, <rows> rows); events: <notable>
Programmer observed: ...
Telemetry shows: <numbers, with columns and time windows>
Conclusion: keep / adjust / rolled back — because ...
Next: <exact retest steps>
Lesson: <anything that could go wrong again → also add to docs/claude/LESSONS.md, or "none">
```

Keep a "Current settings" table and "Open items" list at the top of the newest report up to
date, within the first 100 lines (that's all a new session reads). **Never paste source code or
raw log rows into a report.** `Code: <branch>@<commit>` and the log file name identify them
exactly. The docs check limits new reports to 500 lines and code blocks to 40 lines. That is how the next teammate (in a new chat) knows where things stand.
