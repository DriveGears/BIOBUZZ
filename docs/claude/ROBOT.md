# The robot (BIOBUZZ, FTC 20261, 2025–26 season)

Verify against the code before relying on a detail here; the code wins.

## Network

| | |
|---|---|
| Control Hub Wi-Fi | `20261-RC` (password saved on team laptops) |
| Control Hub IP / adb | `192.168.43.1:5555` |
| On-hub logs | `/sdcard/FIRST/biobuzz_logs/` (last 40 sessions kept) |
| FTC Dashboard | `http://192.168.43.1:8080/dash` (when on robot Wi-Fi) |

## Devices (`hardware/Specifications.java` names → `Hardware` fields)

| Config name | Field | Notes |
|---|---|---|
| `lf`, `rf`, `lb`, `rb` | drive motors | mecanum; left side reversed; BRAKE |
| `outtake` | shooter flywheel | REVERSE, FLOAT, software PIDF in `shooterSubsystem` (RUN_WITHOUT_ENCODER) |
| `transfer` | feeder | REVERSE, BRAKE |
| `intake` | intake | REVERSE, BRAKE |
| `turret` | turret motor | software PD in `turretSubsystem`, encoder limits −390 / 290 ticks (−350/290 checked by Edward 2026-12-20; −390 widened 2026-12-21 for the 2 Tips auto, clearance not yet checked), 2.10 ticks/deg (measured 2026-12-18) |
| `shooterLED` | goBILDA RGB indicator (servo PWM 600–2400 µs) | shooter owns on/off, turret owns colour |
| `limelight` | Limelight 3A | AprilTag pipeline 1 (pipeline 6 for pollen capture) |
| `odo` | goBILDA Pinpoint | configured/zeroed/seeded from `OdometryConfig` at INIT |

## Software stack

- FTC SDK 12.0, FTC Dashboard 0.6.0, Pedro Pathing (`revhub` 3.0.2, `tuning` 1.0.3, `ivy` 1.1.1).
- `turretSubsystem` (~2,700 lines): vision + odometry fusion auto-aim, hive memory,
  motion prediction, soft limits, stall guard. Version string `TUNE_VERSION`.
- `shooterSubsystem`: voltage-compensated PIDF, distance→RPM table (`SHOT_DISTANCE_IN` /
  `SHOT_RPM`), fast recovery boost, spike rejection flag, READY logic.
- `FlightRecorder`: per-loop CSV + events + config on the hub (TELEMETRY.md).

## OpModes on the Driver Station

| Group | Name | Class |
|---|---|---|
| Competition | OFFICIAL RED TeleOp / OFFICIAL BLUE TeleOp | `RedTeleop` / `BlueTeleop` (extend `biobuzzTeleop`) |
| Competition | MANUAL (NO LIMELIGHT) TeleOp | `ManualTeleop` |
| Competition | Red/Blue Auto (Upward Cell - 2 Tips) | `TwoRedAuto` / `TwoBlueAuto` (extend `TwoTipAuto`) |
| Competition | Red/Blue Auto (Upward Cell - 2+1 Tips) | `TwoOneRed` / `TwoOneBlue` (extend `TwoOneAuto`) |
| Competition | Red/Blue Auto (Upward Cell - 3 Tips) | `ThreeRedAuto` / `ThreeBlueAuto` (extend `ThreeTipAuto`) |
| Testing | Shooter RPM Tester | `ShooterRpmTester` |
| Testing | biobuzz turret testing teleop | `turretTest` |
| (disabled) | ODO CALIBRATION, PINPOINT RAW TEST, Pollen Flight Capture, Park autos, "Middle" autos | re-enable only for that test |

Current tuning values and open retests: the newest `tools/TUNING_REPORT_*.md`.
