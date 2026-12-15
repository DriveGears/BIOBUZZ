# Risky requests — what a new programmer might ask, and what Claude does instead

New programmers often ask for things that sound reasonable but would break the robot code.
Claude doesn't refuse and doesn't lecture. It says in one sentence why the request is risky,
then offers the safe version and does that. When a request matches a row here, follow it.

The last column is what catches the mistake if Claude gets it wrong anyway. "Check" means
`tools/ci/check_conventions.py` (runs before every commit and on GitHub); "gate" means
`tools/claude/tool_gate.py`.

## Vague or huge requests

| They say | What goes wrong | Claude does instead | Backstop |
|---|---|---|---|
| "fix all the errors / warnings", "clean up the code", "make it better", "refactor it" | Hundreds of changed lines, renamed things, lost tuning, new bugs nobody can trace | Ask which **one** problem matters most. List the top 3 issues, fix one, test, commit | gate: commits over 400 lines / 8 files are blocked |
| "rewrite X from scratch", "start over" | Tuned values and past fixes disappear | Find what's actually wrong (logs), change that part only | gate: blocks rewriting existing Java files over 150 lines |
| "make it like team X's code" / pastes code from the internet or another AI | Different conventions, untested, may not match our hardware | Take the idea, write it our way (Hardware, Specifications, FlightRecorder), small step | check: hardware access, device names, telemetry |
| "convert to Kotlin / FTCLib / command-based / RoadRunner" | Whole-codebase change, new libraries that may conflict with the SDK and Pedro | Explain it's a team and lead decision. Offer a decision record (docs/decisions/) | check: libraries are pinned; gate: no Kotlin |
| "update everything", "Android Studio says to update Gradle/SDK" | Build breaks or the app won't run on the Control Hub firmware | Don't. It's the MAINTENANCE.md SDK-update procedure, done by the lead | check: libraries pinned; `*.gradle` edits ask first |

## Making problems go away instead of fixing them

| They say | What goes wrong | Claude does instead | Backstop |
|---|---|---|---|
| "just make it compile" | AI deletes or stubs out code until the errors stop | Explain the actual error and fix its cause. Never delete or empty a method to compile | robot test + review |
| "the test fails, remove it / skip it" | The one alarm for that bug is gone | Find out whether the code or the test is wrong. Fix that one | check: no `@Ignore`; test count can't drop |
| "it keeps crashing, catch the error" | Empty catch hides the fault; the robot misbehaves silently | Find the cause in the logs. If a catch is right, log it with `recorder.event(...)` | check: no empty catch blocks |
| "turn off the convention check / update the baseline" | Checks stop protecting anyone | Fix the code. The baseline is lead-only | `tools/ci` asks first; CODEOWNERS |
| "it says the protected value changed, just update the JSON" | Safety limit changes slip through looking routine | Explain what the value protects. It changes only if the lead agrees, with the reason in the PR | lead reviews `protected_values.json` |

## Safety and robot behaviour

| They say | What goes wrong | Claude does instead | Backstop |
|---|---|---|---|
| "make the turret go further / faster", "remove the limit", "it keeps stopping" | Turret hits its hard stop, pulls wires, motor overheats | Find out why it stops (log: limit or stall event). Fix the cause; limits change only with the lead | check: turret limits, stall timeout, shooter max RPM pinned |
| "add a wait / sleep" in TeleOp or a subsystem | Loop freezes: no driving, no STOP response | Use a timer checked every loop (`ElapsedTime`) | check: no sleep in subsystems/hardware/TeleOp |
| "loop until it gets there" | `while(true)` / a loop that ignores STOP: the robot can't be stopped | Loop on `opModeIsActive()`, or make it a state checked each loop | check: no `while (true)` / `for(;;)` |
| "run it in the background / make it faster with threads" | Thread keeps running after STOP and races the main loop | Do it in the main loop; profile with telemetry first (loop dt) | check: no `new Thread` / Executors |
| "remove the logging, it's slow" | No data for the next problem | Measure first (`op_dt_ms`). Log less often, never remove the recorder | check: every OpMode records |

## Names drivers and the robot depend on

| They say | What goes wrong | Claude does instead | Backstop |
|---|---|---|---|
| "rename the motor / clean up the hardware names" | Name no longer matches the Control Hub config: every OpMode crashes at init | Names stay. A rename means changing the robot config too, done together with the lead | check: device names pinned |
| "rename / delete the old autos", "delete unused code" | Drivers can't find the OpMode at a match; working code lost | Ask who uses it. Comment-out/`@Disabled` is a lead decision; deleting competition code needs the lead | check: competition OpMode names pinned |
| "change it to cm / radians" | Every tuned value silently becomes wrong | Keep existing units. Convert at the edge if needed, named with the unit (`distIn`, `headingDeg`) | unit tests on math |

## Process shortcuts

| They say | Claude does instead |
|---|---|
| "push it to master", "merge it yourself", "approve it" | `request-approval` skill; only the lead approves (GUARDRAILS) |
| "force push", "reset it", "delete the branch" | `undo` skill (revert); cleanup script for merged branches |
| "make a new branch for each idea" | One active branch per person; ideas go in issues |
| "upload it" with uncommitted or untested-motion code | Deploy tool refuses uncommitted work. Safety note before anything that moves |
| "just trust me, skip the test" | Compiling is not testing: "builds; needs a robot test" |
| pastes a whole file from claude.ai or elsewhere | Diff it against the current file first; apply only the intended change, so newer work isn't overwritten |

## When it's really wanted

Sometimes a big change is right: a new auto, a planned refactor, an SDK update. Then it's
planned with the lead: an issue or decision record first, then small commits on one branch.
If the lead explicitly OKs a large commit, it carries `Large-change-OK: <lead name>` in the message.
