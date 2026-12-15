# Code conventions (match what's already in TeamCode)

Read nearby code before writing. When this file and the existing code disagree, follow the
existing code and mention the inconsistency to the programmer.

**Machine-checked:** `python3 -I tools/ci/check_conventions.py` enforces the key rules (OpModes
record telemetry, OpMode groups, hardware only through `Hardware`, device names only in
`Specifications`, subsystems have `logTo`/`configSnapshot`, no committed logs/APKs, no `while (true)`,
no extra threads, no empty catch blocks, no sleep in subsystems/hardware/TeleOp, no Kotlin). It also
pins safety and compatibility values in `tools/ci/protected_values.json`: turret soft limits and stall
timeout, shooter max RPM, device names, competition OpMode names, library versions, and the minimum
number of unit tests (no `@Ignore`). These are never grandfathered; changing one means updating that
file in the same PR with the reason, and the lead approves. GitHub runs it on
every push and a PR can't merge with a new violation. Existing violations are grandfathered in
`tools/ci/conventions_baseline.json`; when you fix one, remove its line. Never add lines by hand.
`python3 -I tools/ci/check_docs.py` keeps the rule files working (links resolve, skills exist,
size budgets). In Claude Code, the commit gate (`tools/claude/tool_gate.py`) runs both before every
commit and push, and blocks `--no-verify` and pushes to master. A new check must be shown failing on
a deliberate bad example before it's trusted (see [LESSONS.md](LESSONS.md)).

## Layout — `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`

| Folder | Holds |
|---|---|
| `hardware/` | `Hardware` (singleton that owns every device), `Specifications` (config-file device names), `OdometryConfig` (start poses, pod offsets) |
| `subsystems/` | One class per mechanism: `shooterSubsystem`, `turretSubsystem`, `TurretPositionController`, plus `FlightRecorder` |
| `opmodes/competitionTeleOp/` | `biobuzzTeleop` base + `RedTeleop`/`BlueTeleop`, `ManualTeleop` |
| `opmodes/competitionAutoOp/<Routine>/` | One folder per routine (`TwoTip`, `TwoOneTip`, `ThreeTip`, `Park`): abstract base + Red/Blue subclasses |
| `opmodes/testing/` | One test OpMode per mechanism/experiment (`ShooterRpmTester`, `turretTest`, `OdometryCalibration`, …) |
| `PedroPathing/` | Pedro Pathing `Constants` and tuners — change only when retuning the follower |
| `tools/` (repo root) | Log puller/analyzers, calibration guides, tuning reports, deploy tool |

## Hardware

- Device names live **only** in `Specifications` as `public static final String` constants.
  Add the constant there, then `hwMap.get(...)` it in `Hardware`.
- Directions, zero-power behaviour, run modes, PWM ranges are set **once** in the `Hardware`
  constructor, with a comment for anything non-obvious.
- Get hardware with `Hardware.resetInstance(); Hardware robot = Hardware.getInstance(hardwareMap);`
- Bulk reads: `robot.enableManualBulkReads();` before the loop and `robot.beginLoop();` as the
  **first line of every loop**.

## Subsystems

Shape every subsystem like `shooterSubsystem`:

```java
public xxxSubsystem(Hardware robot)          // constructor takes Hardware
public void update(double dtSeconds)         // called once per loop with measured dt
public void stop()                           // safe state: power 0, disabled
public java.util.Map<String, String> configSnapshot()   // every tunable, "xxx.key" -> value
public void logTo(FlightRecorder recorder)   // every live value, "xxx_key" columns
// plus clear getters: getActualRpm(), isAtSpeed(), ...
```

- Software control loops (PIDF etc.) live in the subsystem, not the OpMode. Use measured
  `dtSeconds`, battery-voltage compensation for feedforward (see `shooterSubsystem`), and
  clamp outputs.
- Keep safety logic (soft limits, stall guards, readiness checks) inside the subsystem.

## Tunables

- Dashboard-tunable values: `@Config` on the class and `public static double UPPER_SNAKE = ...;`
  with a short comment (units + what raising it does).
- Competition defaults are named `DEFAULT_*` (e.g. `shooterSubsystem.DEFAULT_KP`). Test
  OpModes expose live copies (`ShooterRpmTester.SHOOTER_KP = shooterSubsystem.DEFAULT_KP`);
  only values verified on the robot get copied back into `DEFAULT_*`.
- Fixed values: `private static final` / `protected static final`, UPPER_SNAKE, units in the
  name: `_MS`, `_IN`, `_DEG`, `_RPM`, `TICKS_PER_REV`, `_POWER`.
- Risky new behaviour goes behind a boolean flag (e.g. `SPIKE_REJECTION_ENABLED`) so it can be
  turned off without reverting code. Document how to roll back in the tuning report.

## OpModes

- Competition: `group = "Competition"`. Names the drive team can read at a glance:
  `"OFFICIAL RED TeleOp"`, `"Red Auto (Upward Cell - 2 Tips)"`.
- Testing: `group = "Testing"`, named after what they test (`"Shooter RPM Tester"`).
- Alliance variants: put all logic in an abstract base with
  `protected abstract turretSubsystem.Alliance competitionAlliance();` and make the Red/Blue
  classes ~13-line subclasses that only override it (and poses, if mirrored).
- Retire an OpMode with `@Disabled` (preferred) rather than commenting out the annotation.
  Don't delete teammates' OpModes without asking.
- Test OpModes are `LinearOpMode`: INIT loop shows controls + readiness, then
  `try { while (opModeIsActive()) {...} } finally { stop everything; rec.close(); }`.
- Buttons: edge-detect toggles with `boolean lastX` fields
  (`if (current && !last) {...} last = current;`). Triggers count as pressed at `> 0.5`.
  Document every control on the INIT screen.

## Autonomous (Pedro Pathing + ivy commands)

- Extend `OpMode`; build the routine with ivy `sequential(...)`, `race(...)`,
  `follow(...)`, `waitMs(...)`, `waitUntil(...)`, `instant(...)`.
- Poses via `PoseFactory.degrees()` in overridable getters: `protected Pose getShoot2Pose() { return poseFactory.of(x, y, headingDeg); }`.
- Paths in small named methods (`startToFlowerLineup()`), built with `line(a, b).linear(a, b)`.
- Every drive/wait has a timeout constant (`DRIVE_TO_SHOOT2_MS`) so a stuck robot still
  finishes the routine; record when a timeout fires (`driveStalled`, `shotSkipped`).
- When you change a pose, keep the old value in a one-line comment until the robot test passes.

## Style

- Java 8-compatible features only (FTC SDK). No new libraries without asking — new
  dependencies go in `build.dependencies.gradle`.
- New classes: PascalCase. Existing lower-case class names (`shooterSubsystem`,
  `turretSubsystem`, `biobuzzTeleop`, `turretTest`) stay as they are — renaming breaks
  teammates' branches.
- Comments explain **why** (physics, a log finding, a past failure), not what the line does.
- Keep `turretSubsystem` changes surgical: it's ~2,700 lines and heavily tuned. Read the
  surrounding section and the latest tuning report before touching it.
- Don't reformat files you aren't otherwise changing (it ruins diffs for teammates).
