package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** Checks the turret motor controller math (pure, no hardware). */
public class TurretPositionControllerTest {
    private static final double KP = 0.032;
    private static final double KD = 0.003;
    private static final double STICTION = 0.025;
    private static final double TOLERANCE = 2.0;

    private final TurretPositionController controller = new TurretPositionController();

    @Test
    public void stoppedInsideToleranceOutputsZero() {
        TurretPositionController.Output out = controller.calculate(1.0, 0, 0, KP, KD, STICTION, TOLERANCE);
        assertEquals(0.0, out.power, 0.0);
    }

    @Test
    public void positiveErrorDrivesPositive() {
        TurretPositionController.Output out = controller.calculate(50, 0, 0, KP, KD, STICTION, TOLERANCE);
        assertEquals(KP * 50, out.proportional, 1e-12);
        assertEquals(STICTION, out.staticFriction, 1e-12);
        assertTrue(out.power > 0);
    }

    @Test
    public void negativeErrorDrivesNegative() {
        TurretPositionController.Output out = controller.calculate(-50, 0, 0, KP, KD, STICTION, TOLERANCE);
        assertEquals(-STICTION, out.staticFriction, 1e-12);
        assertTrue(out.power < 0);
    }

    @Test
    public void powerIsSumOfTerms() {
        TurretPositionController.Output out = controller.calculate(30, 100, 40, KP, KD, STICTION, TOLERANCE);
        assertEquals(KD * (100 - 40), out.damping, 1e-12);
        assertEquals(out.proportional + out.damping + out.staticFriction, out.power, 1e-12);
    }

    @Test
    public void insideToleranceStillFollowsMovingTarget() {
        TurretPositionController.Output out = controller.calculate(1.0, 200, 0, KP, KD, STICTION, TOLERANCE);
        assertEquals(0.0, out.proportional, 0.0);
        assertTrue("moving target inside tolerance should still get velocity feedforward", out.power > 0);
    }

    @Test
    public void coastingInsideToleranceGetsNoBreakawayPush() {
        // 20261218_141230_teleop t=3787 ms: err +1.0 tick, coasting +4.3 tps, still target.
        // The old code added -STICTION here and kicked the turret away from its target.
        TurretPositionController.Output out = controller.calculate(1.0, 0, 4.3, KP, KD, STICTION, TOLERANCE);
        assertEquals(0.0, out.staticFriction, 0.0);
        assertEquals(KD * -4.3, out.power, 1e-12);
    }

    @Test
    public void stillTargetNeverPushedAwayFromInsideTolerance() {
        // Safety property: for any error inside the tolerance and any coasting speed,
        // the output is only gentle damping (never the breakaway push).
        java.util.Random rnd = new java.util.Random(20261218);
        for (int i = 0; i < 10000; i++) {
            double err = (rnd.nextDouble() * 2 - 1) * TOLERANCE;
            double vel = (rnd.nextDouble() * 2 - 1) * 30;
            TurretPositionController.Output out = controller.calculate(err, 0, vel, KP, KD, STICTION, TOLERANCE);
            assertEquals(0.0, out.staticFriction, 0.0);
            assertTrue(Math.abs(out.power) <= KD * 30 + 1e-12);
        }
    }

    @Test
    public void zeroStictionAddsNothing() {
        TurretPositionController.Output out = controller.calculate(50, 0, 0, KP, KD, 0, TOLERANCE);
        assertEquals(0.0, out.staticFriction, 0.0);
    }
}
