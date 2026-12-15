package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Method;

import org.junit.Test;

/** Sanity checks on turret limits and angle math that a typo could break. */
public class TurretSubsystemConstantsTest {

    @Test
    public void encoderLimitsAreOrdered() {
        assertTrue("MIN_TURRET_TICKS must be below MAX_TURRET_TICKS",
                turretSubsystem.MIN_TURRET_TICKS < turretSubsystem.MAX_TURRET_TICKS);
    }

    @Test
    public void ticksPerDegreeIsPositive() {
        assertTrue(turretSubsystem.TICKS_PER_DEGREE > 0);
        assertEquals(360.0 * turretSubsystem.TICKS_PER_DEGREE, turretSubsystem.TURRET_TICKS_PER_REVOLUTION, 1e-9);
    }

    @Test
    public void tuneVersionIsSet() {
        assertFalse("TUNE_VERSION must name the turret profile", turretSubsystem.TUNE_VERSION.trim().isEmpty());
    }

    @Test
    public void wrapDegKeepsAnglesInMinus180To180() throws Exception {
        Method wrap = turretSubsystem.class.getDeclaredMethod("wrapDeg", double.class);
        wrap.setAccessible(true);
        double[][] cases = {{0, 0}, {190, -170}, {-190, 170}, {360, 0}, {725, 5}, {-725, -5}};
        for (double[] c : cases) {
            assertEquals("wrapDeg(" + c[0] + ")", c[1], (double) wrap.invoke(null, c[0]), 1e-9);
        }
        for (double a = -1000; a <= 1000; a += 7.3) {
            double w = (double) wrap.invoke(null, a);
            assertTrue(w >= -180 && w < 180);
        }
    }
}
