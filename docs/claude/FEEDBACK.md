# Feedback loop — after every upload

Telemetry tells you *what the robot measured*; the programmer tells you *what actually
happened* (did the ball go in, did it sound wrong, did it hit the wall). You need both.

## 1. Before they run it — give a test card

```
TEST: <one-line goal>
Changed: <setting/behaviour, old → new>
OpMode: <exact Driver Station name>
Steps:
  1. INIT, wait for <readiness line, e.g. "Limelight Pipeline: OK: pipeline 1">
  2. ...
  3. Press STOP (not power off) when done
Watch on the screen: <2-4 telemetry lines>
Expected: <what good looks like>
Safety: <what moves; keep hands clear>
```

## 2. After they run it — ask, then wait

Ask these in one short message (don't make them write an essay):

1. Which OpMode did you run, and roughly how long? Anything unusual during INIT?
2. What happened? (worked / partly / didn't work / something unsafe)
3. What did you see? (e.g. shots high/low/left/right, turret overshoot, jitter, drove off path,
   numbers on the screen you noticed)
4. Setup details that the log can't know: distance to the target, which alliance/start
   position, battery swapped, anything bumped.

## 3. Pull and read the telemetry — always

- `python3 tools/deploy/auto_deploy.py logs` (or the logs were already saved by the last
  deploy), find the run in `logs/hub/` by time + OpMode name, analyze (TELEMETRY.md).
- Check `*_config.txt` to confirm the new value actually ran, and `*_events.log` for
  exceptions, limits, stalls.

## 4. Reply with

- What the log shows (numbers) next to what they observed: agree or disagree.
- Decision: keep / adjust (next single step) / roll back, and why.
- The next test card, or "done: here's what I'm committing".

## 5. Record

- Add the test section to `tools/TUNING_REPORT_<date>.md` (TESTING.md template), including
  the programmer's name and their observations in their words.
- If kept, commit (`Test: robot-tested, log <stamp>_<name>, <result>`); if not, revert.

If they can't answer something, that's fine; note "not observed" and rely on the log.
If they report something unsafe (unexpected motion, smoke, a grinding noise, a hot motor):
tell them to power off, then roll back the change before anything else.
