# 0002: Every OpMode records with FlightRecorder

Status: Accepted
Date: 2026-12-15
Decided by: nikitaartsim (programming lead)

## Problem
Tuning and bug fixing by memory ("it felt better") doesn't converge, and a student can't
continue someone else's tuning without data. Some older autos recorded nothing.

## Decision
Every enabled OpMode records with `FlightRecorder` (loop CSV, events, config with the code
version). Subsystems expose `logTo()` and `configSnapshot()`. A behaviour claim needs log
numbers. `check_conventions.py` enforces this for new code. The older OpModes that don't
record yet are grandfathered in `tools/ci/conventions_baseline.json` until they're fixed.

## Options considered
- Driver Station telemetry only: nothing is saved after the run.
- FTC Dashboard graphs only: needs a laptop connected during the run, and nothing is saved.

## Consequences
Slightly more code per OpMode, and logs fill the hub's storage (the deploy tool copies them off).
In return, every test is comparable and tied to the exact code version that ran.
