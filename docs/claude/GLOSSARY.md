# Glossary — the words used in these rules

Claude: use these words the same way every time, and explain one in a sentence when a
programmer seems unsure.

**Robot**
- **Control Hub (RC, robot controller):** the computer on the robot. It makes its own Wi-Fi (`20261-RC`).
- **Driver Station (DS):** the phone or tablet that picks and runs OpModes.
- **OpMode:** one program you pick on the DS. **TeleOp** is driver-controlled; **Auto** runs by itself.
- **Group:** the DS folder an OpMode shows in (`Competition` or `Testing`).
- **Subsystem:** a class for one mechanism (turret, shooter, drive). Owns its hardware and settings.
- **Pedro Pathing:** the library that drives auto paths. **Pinpoint:** the odometry computer
  that tracks robot position. **Limelight:** the camera that sees AprilTags.
- **FTC Dashboard:** browser page for live graphs and live-tuning `@Config` values. Live
  changes are lost when the robot restarts unless they're copied into code.

**Telemetry**
- **FlightRecorder:** the team's logger. Every OpMode uses it. It writes three files per run to
  the robot, which `auto_deploy.py logs` copies to `logs/hub/`.
- **`_loop.csv`:** one row per loop with every logged value. **`_events.log`:** notable moments.
  **`_config.txt`:** settings and code version at the start of the run.
- **`logTo()` / `configSnapshot()`:** what each subsystem adds to the loop log and the config file.
- **`TUNE_VERSION`:** a subsystem's settings version, bumped when its tuning changes.
- **Code version (`branch@commit`):** which code made a log. On the DS and in `_config.txt`.
  `+local` means it was built from uncommitted changes.

**Code and GitHub**
- **Repo:** the BIOBUZZ code on GitHub (DriveGears/BIOBUZZ). **master:** the official branch.
  It's protected and changes only through approved pull requests.
- **Branch:** your own copy to work on, named `<firstname>/<topic>`. One active branch per person.
- **Commit:** a saved step with a message. **Push:** send commits to GitHub.
- **Pull request (PR):** asks the lead to approve a branch into master.
- **Build check (CI):** GitHub's automatic run on every push: convention check, docs check,
  unit tests, build. A PR can't merge unless it passes.
- **Revert:** a new commit that undoes an old one. The team's only way to undo.
- **Tag `comp-<date>-<event>`:** marks exactly which code ran at a competition. Lead only.
- **Grandfathered (baseline):** old rule breaks that are recorded and allowed until fixed. No new ones.
- **APK:** the robot app file the deploy tool installs. **adb:** the tool that installs it over Wi-Fi.

**Process**
- **Upload / deploy:** build, join robot Wi-Fi, install, rejoin home Wi-Fi. One sentence: "upload it".
- **Test card:** what to run, what to watch, and what "good" looks like (FEEDBACK.md).
- **Tuning report:** `tools/TUNING_REPORT_<date>.md`, the record of each day's tests.
- **Handoff note:** `docs/handoff/<branch>.md`, where the work stands for the next session.
- **Lesson:** a mistake written down in LESSONS.md so it becomes a check.
- **Decision record:** `docs/decisions/NNNN-*.md`, why an important choice was made.
