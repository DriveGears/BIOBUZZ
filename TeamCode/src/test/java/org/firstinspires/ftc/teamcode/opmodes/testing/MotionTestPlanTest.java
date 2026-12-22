package org.firstinspires.ftc.teamcode.opmodes.testing;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.Arrays;

/** MotionTestPlan against a simulated robot (no hardware). */
public class MotionTestPlanTest {
    private static final double DT = 0.02;

    /** Runs the plan on a plant where displacement rate = gain * command. Returns the plan. */
    private static MotionTestPlan run(MotionTestPlan plan, double gain, double[] maxAbs, double[] finalDisp) {
        double strafePos = 0, turnPos = 0, t = 0;
        int lastStep = -2;
        for (int i = 0; i < 20000 && !plan.isDone(); i++) {
            double disp = plan.currentKind() == MotionTestPlan.Kind.TURN ? turnPos : strafePos;
            MotionTestPlan.Command c = plan.update(t, disp, true);
            if (c.stepIndex != lastStep) { strafePos = 0; turnPos = 0; lastStep = c.stepIndex; }
            strafePos += gain * 60 * (c.strafe + c.forward) * DT;   // 60 in/s at full power
            turnPos += gain * 300 * c.turn * DT;      // 300 deg/s at full power
            maxAbs[0] = Math.max(maxAbs[0], Math.abs(strafePos));
            maxAbs[1] = Math.max(maxAbs[1], Math.abs(turnPos));
            finalDisp[0] = strafePos;
            finalDisp[1] = turnPos;
            t += DT;
        }
        return plan;
    }

    @Test
    public void standardPlanCompletesWithinLimits() {
        double[] max = new double[2], end = new double[2];
        MotionTestPlan plan = run(new MotionTestPlan(MotionTestPlan.standardPlan()), 1.0, max, end);
        assertTrue(plan.isDone());
        assertNull(plan.getAbortReason());
        assertTrue("strafe stayed inside 18 in + margin", max[0] <= 18 + MotionTestPlan.SAFETY_MARGIN_IN);
        assertTrue("turn stayed inside 60 deg + margin", max[1] <= 60 + MotionTestPlan.SAFETY_MARGIN_DEG);
    }

    @Test
    public void flower2PlanNeverTurnsAndCompletesWithinLimits() {
        for (MotionTestPlan.Step s : MotionTestPlan.flower2Plan()) {
            assertTrue("no turn steps", s.kind != MotionTestPlan.Kind.TURN);
        }
        double[] max = new double[2], end = new double[2];
        MotionTestPlan plan = run(new MotionTestPlan(MotionTestPlan.flower2Plan()), 1.0, max, end);
        assertTrue(plan.isDone());
        assertNull(plan.getAbortReason());
        assertTrue("strafe stayed inside 12 in + margin", max[0] <= 12 + MotionTestPlan.SAFETY_MARGIN_IN);
        assertEquals(0.0, max[1], 1e-9);
    }

    @Test
    public void flower2ForwardBackPlanOnlyDrivesAndCompletes() {
        for (MotionTestPlan.Step s : MotionTestPlan.flower2ForwardBackPlan()) {
            assertTrue("hold or drive only",
                    s.kind == MotionTestPlan.Kind.HOLD || s.kind == MotionTestPlan.Kind.DRIVE);
        }
        double[] max = new double[2], end = new double[2];
        MotionTestPlan plan = run(new MotionTestPlan(MotionTestPlan.flower2ForwardBackPlan()), 1.0, max, end);
        assertTrue(plan.isDone());
        assertNull(plan.getAbortReason());
        assertTrue("drive stayed inside 12 in + margin", max[0] <= 12 + MotionTestPlan.SAFETY_MARGIN_IN);
        assertEquals(0.0, end[0], 1.0);
    }

    @Test
    public void driveStepsCommandForwardOnly() {
        MotionTestPlan plan = new MotionTestPlan(Arrays.asList(MotionTestPlan.Step.drive(0.4, 12, 1)));
        MotionTestPlan.Command c = plan.update(0, 0, true);
        assertEquals(0.4, Math.abs(c.forward), 1e-9);
        assertEquals(0.0, c.strafe, 1e-9);
        assertEquals(0.0, c.turn, 1e-9);
    }

    @Test
    public void flower2WrapPlanTurnsFarEnoughToCrossTheLimitAndCompletes() {
        double ticksPerDeg = org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.TICKS_PER_DEGREE;
        for (MotionTestPlan.Step s : MotionTestPlan.flower2WrapPlan()) {
            if (s.kind == MotionTestPlan.Kind.TURN) {
                // From a ~+300 aim the turn must push past +330 (the blind sector starts there).
                assertTrue("turn moves the aim > 30 ticks", s.amplitude * ticksPerDeg > 30);
            }
        }
        double[] max = new double[2], end = new double[2];
        MotionTestPlan plan = run(new MotionTestPlan(MotionTestPlan.flower2WrapPlan()), 1.0, max, end);
        assertTrue(plan.isDone());
        assertNull(plan.getAbortReason());
        assertTrue("turn stayed inside 40 deg + margin", max[1] <= 40 + MotionTestPlan.SAFETY_MARGIN_DEG);
    }

    @Test
    public void worksWhicheverWayTheMotorsAreWired() {
        double[] max = new double[2], end = new double[2];
        MotionTestPlan plan = run(new MotionTestPlan(MotionTestPlan.standardPlan()), -1.0, max, end);
        assertTrue(plan.isDone());
        assertNull(plan.getAbortReason());
    }

    @Test
    public void eachMoveStepEndsBackNearItsStart() {
        double[] max = new double[2], end = new double[2];
        run(new MotionTestPlan(Arrays.asList(MotionTestPlan.Step.strafe(0.3, 18, 2))), 1.0, max, end);
        assertEquals(0.0, end[0], 1.0);
        assertEquals(18.0, max[0], 1.0);
    }

    @Test
    public void stopsWhenItOvershootsItsLimit() {
        MotionTestPlan plan = new MotionTestPlan(Arrays.asList(MotionTestPlan.Step.strafe(0.3, 18, 1)));
        plan.update(0, 0, true);
        MotionTestPlan.Command c = plan.update(0.1, 18 + MotionTestPlan.SAFETY_MARGIN_IN + 0.1, true);
        assertTrue(c.done);
        assertNotNull(c.abortReason);
        assertEquals(0.0, c.strafe, 0.0);
    }

    @Test
    public void stopsWhenTheRobotDoesNotMove() {
        MotionTestPlan plan = new MotionTestPlan(Arrays.asList(MotionTestPlan.Step.turn(0.3, 60, 1)));
        MotionTestPlan.Command c = null;
        for (double t = 0; t < MotionTestPlan.LEG_TIMEOUT_S + 0.5; t += DT) c = plan.update(t, 0, true);
        assertTrue(c.done);
        assertNotNull(c.abortReason);
        assertEquals(0.0, c.turn, 0.0);
    }

    @Test
    public void stopsWhenOdometryFails() {
        MotionTestPlan plan = new MotionTestPlan(Arrays.asList(MotionTestPlan.Step.strafe(0.3, 18, 1)));
        plan.update(0, 0, true);
        MotionTestPlan.Command c = plan.update(0.02, 2, false);
        assertTrue(c.done);
        assertNotNull(c.abortReason);
    }

    @Test
    public void holdStepsNeverDrive() {
        MotionTestPlan plan = new MotionTestPlan(Arrays.asList(MotionTestPlan.Step.hold(1.0)));
        for (double t = 0; t < 0.9; t += DT) {
            MotionTestPlan.Command c = plan.update(t, 0, false);
            assertEquals(0.0, c.strafe, 0.0);
            assertEquals(0.0, c.turn, 0.0);
        }
    }
}
