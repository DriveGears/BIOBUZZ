package org.firstinspires.ftc.teamcode.subsystems.turret;

import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem;

/** Aim scale + offset applied to every bearing, plus the test OpMode's live trim. */
public final class AimCalibration {
    /** Test-only trim owned by this instance; a new OpMode starts at zero. */
    private double runtimeTrimDeg;

    /** Applies a temporary test trim without changing the competition constant. */
    public void setRuntimeTrimDeg(double trimDeg) {
        runtimeTrimDeg = Double.isFinite(trimDeg)
                ? TurretMath.clamp(trimDeg, -15.0, 15.0) : 0.0;
    }

    public double getRuntimeTrimDeg() { return runtimeTrimDeg; }

    public double getTotalOffsetDeg() { return turretSubsystem.AIM_OFFSET_DEG + runtimeTrimDeg; }

    public double calibratedBearingDeg(double rawBearingDeg) {
        return TurretMath.calibratedAimBearingDeg(
                rawBearingDeg, turretSubsystem.AIM_ANGLE_SCALE, getTotalOffsetDeg());
    }
}
