package org.firstinspires.ftc.teamcode.subsystems.turret;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem;
import org.junit.Test;

/** Turret soft stops and hard-limit fault: the cable-safety logic (pure, no hardware). */
public class SoftLimitsTest {
    private static final int MIN = turretSubsystem.MIN_TURRET_TICKS;
    private static final int MAX = turretSubsystem.MAX_TURRET_TICKS;
    private static final int OVERRUN = turretSubsystem.HARD_LIMIT_OVERRUN_TICKS;
    private static final double OUT = turretSubsystem.MOTOR_DIRECTION_SIGN; // power that increases ticks

    @Test
    public void powerPassesInsideTheRange() {
        assertEquals(0.4 * OUT, SoftLimits.limitPower(0.4 * OUT, (MIN + MAX) / 2), 0.0);
        assertEquals(-0.4 * OUT, SoftLimits.limitPower(-0.4 * OUT, (MIN + MAX) / 2), 0.0);
    }

    @Test
    public void powerPastASoftStopIsBlockedButBackingOffIsAllowed() {
        assertEquals(0.0, SoftLimits.limitPower(0.4 * OUT, MAX), 0.0);
        assertEquals(-0.4 * OUT, SoftLimits.limitPower(-0.4 * OUT, MAX), 0.0);
        assertEquals(0.0, SoftLimits.limitPower(-0.4 * OUT, MIN), 0.0);
        assertEquals(0.4 * OUT, SoftLimits.limitPower(0.4 * OUT, MIN), 0.0);
    }

    @Test
    public void beyondAHardLimitOnlyInwardPowerIsAllowed() {
        int farHigh = MAX + OVERRUN + 1;
        int farLow = MIN - OVERRUN - 1;
        assertEquals(0.0, SoftLimits.limitPower(0.2 * OUT, farHigh), 0.0);
        assertEquals(-0.2 * OUT, SoftLimits.limitPower(-0.2 * OUT, farHigh), 0.0);
        assertEquals(0.0, SoftLimits.limitPower(-0.2 * OUT, farLow), 0.0);
        assertEquals(0.2 * OUT, SoftLimits.limitPower(0.2 * OUT, farLow), 0.0);
    }

    @Test
    public void hardLimitFaultStartsJustPastTheOverrun() {
        assertFalse(SoftLimits.isHardLimitFault(MAX + OVERRUN));
        assertTrue(SoftLimits.isHardLimitFault(MAX + OVERRUN + 1));
        assertFalse(SoftLimits.isHardLimitFault(MIN - OVERRUN));
        assertTrue(SoftLimits.isHardLimitFault(MIN - OVERRUN - 1));
    }

    @Test
    public void resolvedTargetIsAlwaysReachableAndTheSameAngle() {
        SoftLimits limits = new SoftLimits();
        double rev = turretSubsystem.TURRET_TICKS_PER_REVOLUTION;
        for (double requested = -2000; requested <= 2000; requested += 13.7) {
            double resolved = limits.resolveTarget(requested, 0);
            assertTrue("in range: " + requested, resolved >= MIN - 1e-9 && resolved <= MAX + 1e-9);
            double turns = (resolved - requested) / rev;
            boolean sameAngle = Math.abs(turns - Math.rint(turns)) < 1e-6;
            boolean clampedToStop = resolved == MIN || resolved == MAX;
            assertTrue("same angle or a stop: " + requested, sameAngle || clampedToStop);
        }
    }

    @Test
    public void inRangeTargetIsUnchangedAndNanHoldsCurrentPosition() {
        SoftLimits limits = new SoftLimits();
        assertEquals(250.0, limits.resolveTarget(250.0, 0), 1e-9);
        assertEquals(42.0, limits.resolveTarget(Double.NaN, 42), 1e-9);
        assertEquals(MAX, limits.resolveTarget(Double.NaN, MAX + 50), 1e-9);
    }
}
