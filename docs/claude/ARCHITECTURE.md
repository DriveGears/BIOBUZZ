# Architecture: what is a subsystem, what is system

**The rule is ownership.** If exactly one mechanism owns a thing, it lives in that subsystem. If
two or more mechanisms need it, or something must coordinate them, it lives in the system layer.
Read this before adding a class, moving code between classes, or when one subsystem "needs"
another.

```
OpModes (TeleOp, Autos, test OpModes)    read gamepads, pick commands, own the recorder
        │
System layer                              shared resources, robot-wide state, coordination
  Hardware, Specifications                every device, configured once
  Localization (pose)                     odometry + vision fusion, read by anyone
  Indicators (LEDs, rumble)               takes requests, picks a winner by priority
  RobotState (alliance, phase, loaded?)   robot-wide facts
  commands/ (ShootCommand, …)             sequences across several subsystems
        │  values passed down into update(...)
Subsystems                                one per mechanism, never call each other
  shooterSubsystem, turretSubsystem, …    own their actuators, control loop and safety
        │
Pure logic (controllers, tables, math)    no hardware; unit-tested in TeamCode/src/test
```

## A class is a subsystem only if all five are true

1. **It exclusively owns at least one actuator.** No other class commands that motor or servo (R-021).
2. **It runs and stops on its own**: `update(dtSeconds)`, `stop()`, with nothing else running.
3. **Its safety logic is inside it**: its soft limits, stall guard, current and speed caps.
4. **It can be tested alone** with one test OpMode in `opmodes/testing/`.
5. **It never uses another subsystem** (R-020). What it needs from outside (pose, "aimed",
   battery voltage) is passed into `update(...)` as values.

## Something belongs to the system layer if any one is true

- **Shared resource**: the hardware map, bulk reads, loop timing, battery voltage, IMU/Pinpoint,
  camera.
- **Robot-wide state**: alliance, match phase, robot pose, "a game piece is loaded".
- **Coordination**: it runs two or more subsystems in order (spin up → aim → feed). It goes in
  `commands/` and calls subsystems' public methods; subsystems never call back.
- **Cross-cutting service**: logging, config, indicators, fault handling.

## Tie-breakers

- **Sensors**: read by one subsystem → it owns it (the shooter's encoder). Read by two or more →
  system, handed out as read-only values.
- **Shared output** (one LED, two mechanisms that want to colour it): a system service that takes
  requests with a priority and decides each loop. Never "owned by A, borrowed by B".
- **Unsure?** Start it as a subsystem. Move it to system the first time a second subsystem needs
  it, and record the move in an ADR (`docs/decisions/`).
- **Pure logic** (PID math, RPM tables, angle wrapping) is neither: a plain class or static method
  with no hardware, owned by the subsystem that uses it, with a unit test (TESTING.md).

## Applied to BIOBUZZ today

| Thing | Today | Target | Why |
|---|---|---|---|
| Vision + odometry fusion | inside `turretSubsystem` | system `Localization` | Turret, drive and autos all need pose |
| `shooterLED` | shooter sets on/off, turret sets colour | system `Indicators` | One output, two writers (R-021) |
| Battery voltage for feedforward | read in `shooterSubsystem` | system, read once per loop | Every feedforward needs it |
| Shooter flywheel, PIDF, RPM table | `shooterSubsystem` | stays a subsystem | Owns `outtake`, testable alone |
| Turret aim, soft limits, stall guard | `turretSubsystem` | stays a subsystem, smaller | Owns `turret`; gets pose as a value |
| Shoot sequence | spread through TeleOp | `commands/ShootCommand` | Coordinates three mechanisms |

Verify each row against the code before acting; the code wins.

## Moving code to the system layer safely

`turretSubsystem` is ~2,700 lines and heavily tuned, so these moves follow the normal rules:
one move per branch and pull request, behind a flag (`USE_SYSTEM_LOCALIZATION = false` by default),
the same log columns before and after, a robot test with the flag on, then flip the default in its
own commit citing the log (TESTING.md). The `hardware/` folder becomes the system layer's home;
it is protected, so each move needs the lead (GUARDRAILS.md).

## Where rules go follows the same test

- A rule for every subsystem → this file or [CODE_CONVENTIONS.md](CODE_CONVENTIONS.md).
- A rule for one mechanism (turret tick limits, shooter RPM step sizes) → that mechanism's own
  section in [ROBOT.md](ROBOT.md) or its acceptance file in `tools/verify/acceptance/`, read only
  when that subsystem is the task. That keeps every session's reading short.
