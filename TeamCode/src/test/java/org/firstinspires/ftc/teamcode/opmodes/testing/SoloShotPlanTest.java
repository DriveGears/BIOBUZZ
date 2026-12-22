package org.firstinspires.ftc.teamcode.opmodes.testing;

import org.junit.Test;

import java.util.function.Consumer;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

public class SoloShotPlanTest {
    private static final double DT = 0.02;

    private static final class Fixture {
        final SoloShotPlan plan = new SoloShotPlan();
        final SoloShotPlan.Input input = healthy();
        SoloShotPlan.Command command;

        SoloShotPlan.Command tick() {
            input.nowS += DT;
            command = plan.update(input);
            double[] wheels = command.wheelPowers();
            for (double power : wheels) {
                assertTrue(Double.isFinite(power));
                assertTrue(Math.abs(power) <= SoloShotPlan.MAX_WHEEL_POWER + 1e-9);
            }
            double forward = (wheels[0] + wheels[1] + wheels[2] + wheels[3]) * 50 / 4;
            double left = (-wheels[0] + wheels[1] + wheels[2] - wheels[3]) * 35 / 4;
            double headingRate = -(wheels[0] + wheels[1] - wheels[2] - wheels[3]) * 180 / 4;
            input.forwardVelocity += 0.3 * (forward - input.forwardVelocity);
            input.leftVelocity += 0.3 * (left - input.leftVelocity);
            input.headingRate += 0.3 * (headingRate - input.headingRate);
            input.headingRad += Math.toRadians(input.headingRate) * DT;
            input.xIn += (Math.cos(input.headingRad) * input.forwardVelocity
                    - Math.sin(input.headingRad) * input.leftVelocity) * DT;
            input.yIn += (Math.sin(input.headingRad) * input.forwardVelocity
                    + Math.cos(input.headingRad) * input.leftVelocity) * DT;
            return command;
        }

        void start() {
            input.requestStart = true;
            tick();
            input.requestStart = false;
        }

        void finish() {
            for (int iteration = 0; iteration < 3000 && plan.isActive(); iteration++) tick();
            assertEquals(plan.getReason(), SoloShotPlan.State.DONE, plan.getState());
        }
    }

    private static SoloShotPlan.Input healthy() {
        SoloShotPlan.Input input = new SoloShotPlan.Input();
        input.dtS = DT;
        input.xIn = 56;
        input.yIn = 8;
        input.poseValid = input.rateValid = input.deviceReady = input.recorderOk = input.configOk = true;
        input.batteryV = 12.5;
        input.actualRpm = input.targetRpm = 3000;
        input.targetVisible = input.geometryValid = input.rpmReady = input.shooterEnabled = input.autoAimEnabled = true;
        input.clusterId = 30;
        input.targetAgeMs = 20;
        input.rangeIn = 55;
        input.aimErrorTicks = input.aimRateErrorTps = 0;
        return input;
    }

    private static Fixture moving() {
        Fixture fixture = new Fixture();
        fixture.start();
        assertTrue(fixture.plan.isActive());
        return fixture;
    }

    private static void assertStopped(SoloShotPlan.Command command) {
        assertEquals(0, command.forward, 0);
        assertEquals(0, command.right, 0);
        assertEquals(0, command.turn, 0);
    }

    @Test
    public void startupNeverMovesWithoutButtonEdge() {
        Fixture fixture = new Fixture();
        for (int iteration = 0; iteration < 20; iteration++) assertStopped(fixture.tick());
        assertEquals(SoloShotPlan.State.IDLE, fixture.plan.getState());
        assertEquals(0, fixture.plan.getTrial());
    }

    @Test
    public void oneButtonStartsEvenWithFlywheelAlreadyRunning() {
        Fixture fixture = moving();
        assertTrue(fixture.command.forward > 0);
        assertEquals(1, fixture.plan.getTrial());
        assertEquals(SoloShotPlan.State.RUNNING, fixture.plan.getState());
    }

    @Test
    public void secondButtonEdgeCancelsWithoutImmediateRestart() {
        Fixture fixture = moving();
        fixture.input.requestStart = true;
        assertStopped(fixture.tick());
        fixture.input.requestStart = false;
        for (int iteration = 0; iteration < 20; iteration++) assertStopped(fixture.tick());
        assertEquals(SoloShotPlan.State.ABORTED, fixture.plan.getState());
        assertEquals(1, fixture.plan.getTrial());
    }

    @Test
    public void stickTakeoverCancelsScript() {
        Fixture fixture = moving();
        fixture.input.cancel = true;
        assertStopped(fixture.tick());
        assertEquals(SoloShotPlan.State.ABORTED, fixture.plan.getState());
    }

    @Test
    public void allPatternsGoOutAndBackToTheirStart() {
        for (SoloShotPlan.Pattern pattern : SoloShotPlan.Pattern.values()) {
            Fixture fixture = new Fixture();
            fixture.input.pattern = pattern;
            fixture.start();
            fixture.finish();
            assertTrue(Math.hypot(fixture.input.xIn - 56, fixture.input.yIn - 8) < 1.2);
            assertEquals(1, fixture.plan.getLeg());
            assertStopped(fixture.command);
        }
    }

    @Test
    public void threeCyclesCompleteSixLegs() {
        Fixture fixture = new Fixture();
        fixture.input.cycles = 3;
        fixture.start();
        fixture.finish();
        assertEquals(5, fixture.plan.getLeg());
        assertTrue(Math.hypot(fixture.input.xIn - 56, fixture.input.yIn - 8) < 1.2);
    }

    @Test
    public void ninetyDegreeStartRotatesPathWithoutRotatingRobot() {
        Fixture fixture = new Fixture();
        fixture.input.headingRad = Math.PI / 2;
        fixture.start();
        assertEquals(56, fixture.plan.getFarXIn(), 1e-9);
        assertEquals(32, fixture.plan.getFarYIn(), 1e-9);
        fixture.finish();
        assertEquals(Math.PI / 2, fixture.input.headingRad, 0.01);
    }

    @Test
    public void leftPathUsesNormalMecanumSignAndReturnReverses() {
        Fixture fixture = new Fixture();
        fixture.input.pattern = SoloShotPlan.Pattern.LEFT_RIGHT;
        fixture.start();
        assertTrue(fixture.command.right < 0);
        for (int iteration = 0; iteration < 1000 && fixture.plan.getLeg() == 0; iteration++) fixture.tick();
        fixture.tick();
        assertEquals(1, fixture.plan.getLeg());
        assertTrue(fixture.command.right > 0);
    }

    @Test
    public void defaultEndpointIsInwardFromConfirmedStart() {
        Fixture fixture = moving();
        assertEquals(80, fixture.plan.getFarXIn(), 0);
        assertEquals(8, fixture.plan.getFarYIn(), 0);
    }

    @Test
    public void pathAnchorsAtCurrentPoseNotOldGlobalStart() {
        Fixture fixture = new Fixture();
        fixture.input.xIn = 70;
        fixture.input.yIn = 30;
        fixture.start();
        assertEquals(94, fixture.plan.getFarXIn(), 0);
        assertEquals(30, fixture.plan.getFarYIn(), 0);
        fixture.finish();
        assertTrue(Math.hypot(fixture.input.xIn - 70, fixture.input.yIn - 30) < 1.2);
    }

    @Test
    public void invalidSpeedDistanceCyclesOrPatternCannotLaunch() {
        for (double speed : new double[]{Double.NaN, Double.POSITIVE_INFINITY, 0, 5, 16}) {
            assertRejected(input -> input.speedInPerS = speed);
        }
        for (double distance : new double[]{Double.NaN, 0, 5, 25}) {
            assertRejected(input -> input.distanceIn = distance);
        }
        assertRejected(input -> input.cycles = 0);
        assertRejected(input -> input.cycles = 4);
        assertRejected(input -> input.pattern = null);
    }

    private static void assertRejected(Consumer<SoloShotPlan.Input> change) {
        Fixture fixture = new Fixture();
        change.accept(fixture.input);
        fixture.start();
        assertStopped(fixture.command);
        assertEquals(0, fixture.plan.getTrial());
        assertFalse(fixture.plan.isActive());
    }

    @Test
    public void fieldBoundaryRejectsPlannedEndpoint() {
        assertRejected(input -> input.xIn = 130);
        assertRejected(input -> { input.yIn = 130; input.pattern = SoloShotPlan.Pattern.LEFT_RIGHT; });
    }

    @Test
    public void chassisMustStopBeforeLaunching() {
        assertRejected(input -> input.forwardVelocity = 2);
        assertRejected(input -> input.headingRate = 6);
    }

    @Test
    public void healthBatteryTimingAndHardFaultsAbort() {
        assertFault(input -> input.poseValid = false);
        assertFault(input -> input.rateValid = false);
        assertFault(input -> input.deviceReady = false);
        assertFault(input -> input.odometryAgeMs = 101);
        assertFault(input -> input.odometryAgeMs = Double.NaN);
        assertFault(input -> input.xIn = Double.NaN);
        assertFault(input -> input.forwardVelocity = Double.POSITIVE_INFINITY);
        assertFault(input -> input.batteryV = 10);
        assertFault(input -> input.batteryV = Double.NaN);
        assertFault(input -> input.recorderOk = false);
        assertFault(input -> input.configOk = false);
        assertFault(input -> input.hardFault = true);
        assertFault(input -> input.dtS = 0.2);
        assertFault(input -> input.nowS = Double.NaN);
        assertFault(input -> input.headingRad = Math.toRadians(7));
        assertFault(input -> input.forwardVelocity = 23);
        assertFault(input -> input.headingRate = 46);
    }

    private static void assertFault(Consumer<SoloShotPlan.Input> change) {
        Fixture fixture = moving();
        change.accept(fixture.input);
        assertStopped(fixture.tick());
        assertEquals(fixture.plan.getReason(), SoloShotPlan.State.ABORTED, fixture.plan.getState());
    }

    @Test
    public void poseJumpStopsImmediately() { assertFault(input -> input.xIn += 4); }

    @Test
    public void backwardsClockStopsImmediately() { assertFault(input -> input.nowS -= 1); }

    @Test
    public void gradualWrongDirectionStops() {
        Fixture fixture = moving();
        for (int iteration = 0; iteration < 12 && fixture.plan.isActive(); iteration++) {
            fixture.input.forwardVelocity = -8;
            fixture.input.xIn -= 0.3;
            fixture.tick();
        }
        assertEquals(SoloShotPlan.State.ABORTED, fixture.plan.getState());
        assertStopped(fixture.command);
    }

    @Test
    public void gradualCrossTrackEscapeStops() {
        Fixture fixture = moving();
        for (int iteration = 0; iteration < 30 && fixture.plan.isActive(); iteration++) {
            fixture.input.yIn += 0.4;
            fixture.tick();
        }
        assertEquals(SoloShotPlan.State.ABORTED, fixture.plan.getState());
        assertStopped(fixture.command);
    }

    @Test
    public void stalledRobotDoesNotDriveForever() {
        Fixture fixture = moving();
        for (int iteration = 0; iteration < 110 && fixture.plan.isActive(); iteration++) {
            fixture.input.xIn = 56;
            fixture.input.forwardVelocity = 0;
            fixture.tick();
        }
        assertEquals(SoloShotPlan.State.ABORTED, fixture.plan.getState());
        assertTrue(fixture.plan.getReason().contains("stalled"));
    }

    @Test
    public void reversalPausesInsteadOfInstantlyReversing() {
        Fixture fixture = moving();
        for (int iteration = 0; iteration < 1000 && fixture.plan.getState() != SoloShotPlan.State.PAUSED; iteration++) fixture.tick();
        assertEquals(SoloShotPlan.State.PAUSED, fixture.plan.getState());
        int leg = fixture.plan.getLeg();
        for (int iteration = 0; iteration < 10; iteration++) {
            assertStopped(fixture.tick());
            assertEquals(leg, fixture.plan.getLeg());
        }
    }

    @Test
    public void unfinishedSettlingTimesOutBeforeReversal() {
        Fixture fixture = moving();
        for (int iteration = 0; iteration < 1000 && fixture.plan.getState() != SoloShotPlan.State.PAUSED; iteration++) fixture.tick();
        for (int iteration = 0; iteration < 170 && fixture.plan.isActive(); iteration++) {
            fixture.input.forwardVelocity = 2;
            fixture.tick();
        }
        assertEquals(SoloShotPlan.State.ABORTED, fixture.plan.getState());
        assertStopped(fixture.command);
    }

    @Test
    public void completedPathDoesNotRestartWithoutNewEdge() {
        Fixture fixture = moving();
        fixture.finish();
        for (int iteration = 0; iteration < 100; iteration++) assertStopped(fixture.tick());
        assertEquals(1, fixture.plan.getTrial());
    }

    @Test
    public void repeatedRunsKeepSameAnchorInsteadOfAccumulatingEndpointTolerance() {
        Fixture fixture = moving();
        fixture.finish();
        fixture.start();
        assertEquals(80, fixture.plan.getFarXIn(), 0);
        assertEquals(8, fixture.plan.getFarYIn(), 0);
        fixture.finish();
        fixture.input.cancel = true;
        fixture.tick();
        fixture.input.cancel = false;
        fixture.input.xIn = 70;
        fixture.input.forwardVelocity = 0;
        fixture.start();
        assertEquals(94, fixture.plan.getFarXIn(), 0);
    }

    @Test
    public void dashboardChangesDoNotAlterActivePath() {
        Fixture fixture = moving();
        fixture.input.pattern = SoloShotPlan.Pattern.DIAGONAL;
        fixture.input.distanceIn = 6;
        fixture.input.cycles = 3;
        fixture.finish();
        assertEquals(SoloShotPlan.Pattern.FORWARD_BACK, fixture.plan.getPattern());
        assertEquals(1, fixture.plan.getLeg());
        assertEquals(80, fixture.plan.getFarXIn(), 0);
    }

    @Test
    public void pathButtonNeverRequestsFeedingByItself() {
        Fixture fixture = moving();
        assertFalse(fixture.plan.updateFeed(fixture.input, false, true));
        fixture.finish();
        assertFalse(fixture.plan.updateFeed(fixture.input, false, true));
    }

    @Test
    public void scriptedFeedWaitsForInitialRpmRecovery() {
        Fixture fixture = moving();
        fixture.input.rpmReady = false;
        assertFalse(fixture.plan.updateFeed(fixture.input, true, true));
        fixture.input.rpmReady = true;
        assertTrue(fixture.plan.updateFeed(fixture.input, true, true));
    }

    @Test
    public void normalShotDipDoesNotChopHeldFeed() {
        Fixture fixture = moving();
        assertTrue(fixture.plan.updateFeed(fixture.input, true, true));
        fixture.input.rpmReady = false;
        fixture.input.actualRpm = 2700;
        assertTrue(fixture.plan.updateFeed(fixture.input, true, true));
        fixture.input.actualRpm = 2000;
        assertFalse(fixture.plan.updateFeed(fixture.input, true, true));
    }

    @Test
    public void eachNewPressRequiresRpmRecoveryAgain() {
        Fixture fixture = moving();
        assertTrue(fixture.plan.updateFeed(fixture.input, true, true));
        assertFalse(fixture.plan.updateFeed(fixture.input, false, true));
        fixture.input.rpmReady = false;
        assertFalse(fixture.plan.updateFeed(fixture.input, true, true));
    }

    @Test
    public void unreachableAimAndLostVisionBlockScriptedFeed() {
        Fixture fixture = moving();
        fixture.input.clamped = true;
        assertFalse(fixture.plan.updateFeed(fixture.input, true, true));
        fixture.input.clamped = false;
        fixture.input.targetVisible = false;
        assertFalse(fixture.plan.updateFeed(fixture.input, true, true));
        fixture.input.targetVisible = true;
        fixture.input.clusterId = 42;
        assertFalse(fixture.plan.updateFeed(fixture.input, true, true));
        fixture.input.clusterId = 34;
        fixture.input.targetAgeMs = 121;
        assertFalse(fixture.plan.updateFeed(fixture.input, true, true));
    }

    @Test
    public void disabledShooterAndFaultBlockEvenManualFeed() {
        Fixture fixture = new Fixture();
        fixture.input.shooterEnabled = false;
        assertFalse(fixture.plan.updateFeed(fixture.input, true, true));
        fixture.input.shooterEnabled = true;
        fixture.input.hardFault = true;
        assertFalse(fixture.plan.updateFeed(fixture.input, true, true));
        fixture.input.hardFault = false;
        fixture.input.actualRpm = Double.NaN;
        assertFalse(fixture.plan.updateFeed(fixture.input, true, true));
    }

    @Test
    public void canceledPathRequiresAReleaseBeforeFeedingAgain() {
        Fixture fixture = moving();
        assertTrue(fixture.plan.updateFeed(fixture.input, true, true));
        fixture.input.cancel = true;
        fixture.tick();
        assertFalse(fixture.plan.updateFeed(fixture.input, true, true));
        assertFalse(fixture.plan.updateFeed(fixture.input, false, true));
        assertTrue(fixture.plan.updateFeed(fixture.input, true, true));
    }

    @Test
    public void heldFeedStaysGuardedAfterPathCompletes() {
        Fixture fixture = moving();
        assertTrue(fixture.plan.updateFeed(fixture.input, true, true));
        fixture.finish();
        fixture.input.targetVisible = false;
        assertFalse(fixture.plan.updateFeed(fixture.input, true, true));
        assertTrue(fixture.plan.isFeedGuarded());
    }

    @Test
    public void manualModeKeepsNormalAAndBumpGateBehavior() {
        Fixture fixture = new Fixture();
        fixture.input.autoAimEnabled = false;
        fixture.input.targetVisible = false;
        fixture.input.rpmReady = false;
        assertTrue(fixture.plan.updateFeed(fixture.input, true, true));
        assertFalse(fixture.plan.updateFeed(fixture.input, true, false));
    }

    @Test
    public void strictFeedRejectsNonfiniteRangeAndAimRate() {
        SoloShotPlan.Input input = healthy();
        assertNull(SoloShotPlan.shotBlock(input, true));
        input.rangeIn = Double.NaN;
        assertNotNull(SoloShotPlan.shotBlock(input, true));
        input.rangeIn = 55;
        input.aimRateErrorTps = Double.NaN;
        assertNotNull(SoloShotPlan.shotBlock(input, true));
    }

    @Test
    public void snapshotRecordsDriveAndSafetyParameters() {
        assertEquals("0.4", SoloShotPlan.configSnapshot().get("solo.reversal_pause_s"));
        assertEquals("10.5", SoloShotPlan.configSnapshot().get("solo.min_battery_v"));
        assertTrue(SoloShotPlan.configSnapshot().containsKey("solo.left_velocity_kp"));
    }
}
