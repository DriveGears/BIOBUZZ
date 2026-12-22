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
    private static final int INSET = turretSubsystem.LIMIT_TARGET_INSET_TICKS;
    private static final double REV = turretSubsystem.TURRET_TICKS_PER_REVOLUTION;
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
            assertTrue("in range: " + requested,
                    resolved >= MIN + INSET - 1e-9 && resolved <= MAX - INSET + 1e-9);
            double turns = (resolved - requested) / rev;
            boolean sameAngle = Math.abs(turns - Math.rint(turns)) < 1e-6;
            boolean clampedToStop = resolved == MIN + INSET || resolved == MAX - INSET;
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

    @Test
    public void targetsAtALimitStopInsideItSoTheTurretCanSettle() {
        SoftLimits limits = new SoftLimits();
        assertEquals(MAX - INSET, limits.resolveTarget(MAX - 2, 0), 1e-9);
        assertEquals(MIN + INSET, limits.resolveTarget(MIN + 2, 0), 1e-9);
        assertEquals(MAX - INSET - 5, limits.resolveTarget(MAX - INSET - 5, 0), 1e-9);
    }

    /** 20261222_120217_auto at shoot2: turret near -374, target 2 deg past -390 (+366.6). */
    @Test
    public void targetJustPastTheNegativeStopHoldsThatStopNotTheOppositeOne() {
        double requested = MIN - 4 + REV;             // same angle as 4 ticks past MIN
        SoftLimits limits = new SoftLimits();
        assertEquals(MIN + INSET, limits.resolveTarget(requested, MIN + 16), 1e-9);
        assertEquals(MIN + INSET, new SoftLimits().resolveTarget(MIN - 4, MIN + 16), 1e-9);
    }

    @Test
    public void unreachableTargetHoldsTheStopNearestByAngle() {
        double gap = REV - (MAX - MIN);               // width of the unreachable sector, ticks
        if (gap <= 2) return;                         // no blind sector with these limits
        // Just past MAX, written either way round: hold MAX.
        assertEquals(MAX - INSET, new SoftLimits().resolveTarget(MAX + 1, MIN + 50), 1e-9);
        assertEquals(MAX - INSET, new SoftLimits().resolveTarget(MAX + 1 - REV, MIN + 50), 1e-9);
        // Just short of MIN's angle (from the far side): hold MIN even with the turret near MAX.
        assertEquals(MIN + INSET, new SoftLimits().resolveTarget(MIN - 1, MAX - 50), 1e-9);
        assertEquals(MIN + INSET, new SoftLimits().resolveTarget(MIN - 1 + REV, MAX - 50), 1e-9);
    }

    @Test
    public void smallAimChangesInTheBlindSectorDoNotSwingTheTurretAcross() {
        int hold = turretSubsystem.LIMIT_SWING_HOLD_TICKS;
        double gap = REV - (MAX - MIN);
        if (gap <= hold + 2) return;                  // every blind aim is within the hold zone
        double closeToMin = MAX + (gap - hold) + 1;    // blind; within the hold zone of MIN
        assertEquals(MIN + INSET, new SoftLimits().resolveTarget(closeToMin, MIN + 15), 1e-9);
        assertEquals(MAX - INSET, new SoftLimits().resolveTarget(closeToMin, MAX - 15), 1e-9);
        double farFromMin = MAX + 1;                  // more than the hold zone from MIN
        assertEquals(MAX - INSET, new SoftLimits().resolveTarget(farFromMin, MIN + 15), 1e-9);
    }
}
