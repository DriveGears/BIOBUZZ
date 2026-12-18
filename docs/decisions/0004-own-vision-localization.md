# 0004: Own vision localization instead of Limelight MegaTag

Status: Proposed
Date: 2026-12-17
Decided by: Emil (lead approval pending)

## Problem
We want the Limelight to correct Pinpoint odometry so the saved hive position and turret aim stay
accurate. Limelight's built-in robot localization (MegaTag) needs a field map (`.fmap`) of every tag's
position. No published map exists for this field's hive (tags 30–45), and the map on the camera is from
an old game: with marker size 82.55 mm the Limelight shows "AprilTag size mismatch: Slider Value:
82.550mm, Map Value: 165.100mm". MegaTag also assumes the camera is fixed to the robot; ours is on the
turret, so its robot pose would be wrong whenever the turret turns.

## Decision
Compute the robot's field position in our own code: per-tag camera-to-tag poses from the Limelight +
the turret angle at the frame's capture time + a tag map kept in code. The tag map is measured by the
robot itself (odometry + camera from a known start position), not with a tape measure.

## Options considered
- Make our own `.fmap` for MegaTag: needs the same tag measurements, lives as a file on the camera
  (not in git, easy to overwrite, as happened with the old map), and still needs turret math in code
  (MegaTag2 also needs heading + turret angle sent every loop).
- Measure tag positions by hand: tape-measure errors of an inch or more over a full field; the robot
  can measure more consistently.

## Consequences
- Easier: everything is versioned, unit-testable and logged step by step; the turret is part of the
  math from the start.
- Harder: we average multiple tags ourselves (Limelight's multi-tag solve did this for us).
- Camera settings this relies on: Pipeline 1 marker size **82.55 mm** (real tag edge). Changing it
  scales every 3D position. Distance (`ClusterAimCalculator`, from ty) does not depend on it;
  `BankAim`'s side estimate does, and was reading 2× before (marker was 165.1).
- Odometry also drives the autos: the fused position stays behind an on/off flag, logging-only first.
- Revisit if an official `.fmap` for this field appears, or our solve is noisier than MegaTag would be.
