package org.firstinspires.ftc.teamcode.subsystems.turret;

import org.firstinspires.ftc.teamcode.opmodes.testing.SoloShotPlan;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

public class OdometryShotRangeTest {
    private static OdometryShotRange.Sample sample(double nowMs) {
        OdometryShotRange.Sample sample = new OdometryShotRange.Sample();
        sample.nowMs = nowMs;
        sample.referenceEpoch = 1;
        sample.cluster = 30;
        sample.rawPose = new double[]{0, 0, 0};
        sample.healthy = true;
        sample.odometryAgeMs = 10;
        sample.baselineIn = 60;
        return sample;
    }

    private static OdometryShotRange.Sample seed(OdometryShotRange range, boolean enabled) {
        OdometryShotRange.Sample sample = sample(0);
        range.update(sample, enabled);
        for (int frame = 1; frame <= 3; frame++) {
            sample.nowMs = frame * 20;
            sample.observation = new OdometryShotRange.Observation(sample.nowMs - 10, 30, 80, 0);
            range.update(sample, enabled);
        }
        return sample;
    }

    @Test public void requiresThreeDistinctConsistentFrames() {
        OdometryShotRange range = new OdometryShotRange();
        OdometryShotRange.Sample sample = sample(20);
        sample.observation = new OdometryShotRange.Observation(10, 30, 80, 0);
        range.update(sample, false);
        assertFalse(range.isValid());
        sample.nowMs = 40;
        range.update(sample, false);
        assertEquals(1, range.getPendingFrames());
        sample.nowMs = 60;
        sample.observation = new OdometryShotRange.Observation(50, 30, 80, 0);
        range.update(sample, false);
        assertFalse(range.isValid());
        sample.nowMs = 80;
        sample.observation = new OdometryShotRange.Observation(70, 30, 80, 0);
        range.update(sample, false);
        assertTrue(range.isValid());
    }

    @Test public void shadowNeverChangesBaselineOrAllowsActiveFeed() {
        OdometryShotRange range = new OdometryShotRange();
        seed(range, false);
        assertEquals(80, range.getRangeIn(), 1e-9);
        assertEquals(60, range.getSelectedIn(), 1e-9);
        assertFalse(range.isUsingOdometry());
        assertFalse(range.isFeedAllowed());
    }

    @Test public void approachesAndRetreatsWhileCameraIsFeedFrozen() {
        OdometryShotRange range = new OdometryShotRange();
        OdometryShotRange.Sample sample = seed(range, false);
        sample.nowMs = 160;
        sample.frozen = true;
        sample.rawPose[0] = 8;
        sample.observation = new OdometryShotRange.Observation(150, 30, 120, 0);
        range.update(sample, false);
        assertEquals(72, range.getRangeIn(), 1e-9);
        sample.nowMs = 260;
        sample.rawPose[0] = 0;
        range.update(sample, false);
        assertEquals(80, range.getRangeIn(), 1e-9);
        assertEquals(OdometryShotRange.Reason.PROPAGATED, range.getReason());
    }

    @Test public void strafeUsesVectorDistanceRatherThanSubtractingSpeed() {
        OdometryShotRange range = new OdometryShotRange();
        OdometryShotRange.Sample sample = seed(range, false);
        sample.nowMs = 160;
        sample.observation = null;
        sample.rawPose[1] = 6;
        range.update(sample, false);
        assertEquals(Math.hypot(80, 6), range.getRangeIn(), 1e-9);
    }

    @Test public void diagonalAndRotatedRearGeometryRoundTrips() {
        double[] capturePose = new double[]{25, 12, Math.toRadians(130)};
        double[] target = TurretMath.fieldPointFromBearing(capturePose, 179, 60);
        OdometryShotRange range = new OdometryShotRange();
        OdometryShotRange.Sample sample = sample(0);
        sample.rawPose = capturePose.clone();
        range.update(sample, false);
        for (int frame = 1; frame <= 3; frame++) {
            sample.nowMs = frame * 20;
            sample.observation = new OdometryShotRange.Observation(sample.nowMs - 10, 30, target[0], target[1]);
            range.update(sample, false);
        }
        assertEquals(60, range.getRangeIn(), 1e-9);
        sample.nowMs = 160;
        sample.observation = null;
        sample.rawPose[0] += 3;
        sample.rawPose[1] += 4;
        sample.rawPose[2] += .2;
        range.update(sample, false);
        assertEquals(TurretMath.bearingDistanceTo(sample.rawPose, target[0], target[1])[1], range.getRangeIn(), 1e-9);
    }

    @Test public void smoothsSmallVisionCorrections() {
        OdometryShotRange range = new OdometryShotRange();
        OdometryShotRange.Sample sample = seed(range, false);
        sample.nowMs = 80;
        sample.observation = new OdometryShotRange.Observation(70, 30, 85, 0);
        range.update(sample, false);
        assertEquals(81, range.getRangeIn(), 1e-9);
        assertEquals(5, range.getResidualIn(), 1e-9);
    }

    @Test public void isolatedOutlierCannotMoveAnchor() {
        OdometryShotRange range = new OdometryShotRange();
        OdometryShotRange.Sample sample = seed(range, false);
        sample.nowMs = 80;
        sample.observation = new OdometryShotRange.Observation(70, 30, 120, 0);
        range.update(sample, false);
        assertEquals(80, range.getRangeIn(), 1e-9);
        assertEquals(1, range.getPendingFrames());
    }

    @Test public void reseedNeedsThreeMatchingFramesAndHandoffSettles() {
        OdometryShotRange range = new OdometryShotRange();
        OdometryShotRange.Sample sample = seed(range, true);
        for (int frame = 4; frame <= 6; frame++) {
            sample.nowMs = frame * 20;
            sample.observation = new OdometryShotRange.Observation(sample.nowMs - 10, 30, 100, 0);
            range.update(sample, true);
            if (frame < 6) assertEquals(80, range.getRangeIn(), 1e-9);
        }
        assertEquals(100, range.getRangeIn(), 1e-9);
        assertFalse(range.isFeedAllowed());
    }

    @Test public void confirmationExpiresAcrossLongFrameGap() {
        OdometryShotRange range = new OdometryShotRange();
        OdometryShotRange.Sample sample = sample(20);
        sample.observation = new OdometryShotRange.Observation(10, 30, 80, 0);
        range.update(sample, false);
        sample.nowMs = 160;
        sample.observation = null;
        range.update(sample, false);
        sample.nowMs = 260;
        sample.observation = new OdometryShotRange.Observation(250, 30, 80, 0);
        range.update(sample, false);
        assertEquals(1, range.getPendingFrames());
        assertFalse(range.isValid());
    }

    @Test public void sourceHandoffIsRateLimitedAndBlocksFeedUntilClose() {
        OdometryShotRange range = new OdometryShotRange();
        OdometryShotRange.Sample sample = seed(range, true);
        assertTrue(range.isUsingOdometry());
        assertEquals(60.8, range.getSelectedIn(), 1e-9);
        assertFalse(range.isFeedAllowed());
        sample.observation = null;
        for (int step = 1; step <= 25; step++) {
            sample.nowMs += 20;
            double previous = range.getSelectedIn();
            range.update(sample, true);
            assertTrue(Math.abs(range.getSelectedIn() - previous) <= .8000001);
        }
        assertEquals(80, range.getSelectedIn(), 1e-9);
        assertTrue(range.isFeedAllowed());
    }

    @Test public void disablingRestoresExactBaseline() {
        OdometryShotRange range = new OdometryShotRange();
        OdometryShotRange.Sample sample = seed(range, true);
        sample.nowMs += 20;
        range.update(sample, false);
        assertEquals(60, range.getSelectedIn(), 1e-9);
        assertFalse(range.isUsingOdometry());
    }

    @Test public void staleOdometryDropsAnchorAndBlocksFeed() {
        OdometryShotRange range = new OdometryShotRange();
        OdometryShotRange.Sample sample = seed(range, true);
        sample.nowMs += 20;
        sample.odometryAgeMs = 101;
        range.update(sample, true);
        assertFalse(range.isValid());
        assertFalse(range.isFeedAllowed());
        assertEquals(OdometryShotRange.Reason.ODOMETRY_INVALID, range.getReason());
    }

    @Test public void unhealthyPoseRequiresNewConfirmation() {
        OdometryShotRange range = new OdometryShotRange();
        OdometryShotRange.Sample sample = seed(range, true);
        sample.nowMs += 20;
        sample.healthy = false;
        range.update(sample, true);
        sample.nowMs += 20;
        sample.healthy = true;
        sample.observation = new OdometryShotRange.Observation(sample.nowMs - 10, 30, 80, 0);
        range.update(sample, true);
        assertFalse(range.isValid());
        assertEquals(1, range.getPendingFrames());
    }

    @Test public void epochChangeCannotReuseOldAnchor() {
        OdometryShotRange range = new OdometryShotRange();
        OdometryShotRange.Sample sample = seed(range, false);
        sample.nowMs += 20;
        sample.referenceEpoch++;
        sample.observation = null;
        range.update(sample, false);
        assertFalse(range.isValid());
    }

    @Test public void cellChangeRequiresFreshMatchingObservations() {
        OdometryShotRange range = new OdometryShotRange();
        OdometryShotRange.Sample sample = seed(range, false);
        sample.nowMs += 20;
        sample.cluster = 34;
        sample.observation = new OdometryShotRange.Observation(sample.nowMs - 10, 30, 80, 0);
        range.update(sample, false);
        assertFalse(range.isValid());
        assertEquals(0, range.getPendingFrames());
    }

    @Test public void calibrationChangeDropsAnchor() {
        OdometryShotRange range = new OdometryShotRange();
        OdometryShotRange.Sample sample = seed(range, false);
        sample.nowMs += 20;
        sample.calibrationSignature++;
        sample.observation = null;
        range.update(sample, false);
        assertFalse(range.isValid());
    }

    @Test public void outOfRangeObservationCannotSeed() {
        OdometryShotRange range = new OdometryShotRange();
        OdometryShotRange.Sample sample = sample(0);
        for (int frame = 1; frame <= 3; frame++) {
            sample.nowMs = frame * 20;
            sample.observation = new OdometryShotRange.Observation(sample.nowMs - 10, 30, 240, 0);
            range.update(sample, true);
        }
        assertFalse(range.isValid());
        assertFalse(range.isFeedAllowed());
    }

    @Test public void translationJumpInvalidates() {
        OdometryShotRange range = new OdometryShotRange();
        OdometryShotRange.Sample sample = seed(range, false);
        sample.nowMs += 20;
        sample.rawPose[0] = 20;
        range.update(sample, false);
        assertFalse(range.isValid());
        assertEquals(OdometryShotRange.Reason.POSE_JUMP, range.getReason());
    }

    @Test public void headingJumpInvalidatesButWrapDoesNot() {
        OdometryShotRange range = new OdometryShotRange();
        OdometryShotRange.Sample sample = seed(range, false);
        sample.nowMs += 20;
        sample.rawPose[2] = Math.PI;
        range.update(sample, false);
        assertEquals(OdometryShotRange.Reason.POSE_JUMP, range.getReason());
        sample.nowMs += 20;
        sample.rawPose[2] = -Math.PI;
        range.update(sample, false);
        assertFalse(range.getReason() == OdometryShotRange.Reason.POSE_JUMP);
    }

    @Test public void longLoopAndClockRollbackInvalidate() {
        for (double changeMs : new double[]{151, -1, 0, Double.NaN}) {
            OdometryShotRange range = new OdometryShotRange();
            OdometryShotRange.Sample sample = seed(range, false);
            sample.nowMs += changeMs;
            range.update(sample, false);
            assertFalse(range.isValid());
            assertEquals(OdometryShotRange.Reason.CLOCK_INVALID, range.getReason());
        }
    }

    @Test public void nonfinitePoseAndObservationsCannotBecomeRange() {
        OdometryShotRange range = new OdometryShotRange();
        OdometryShotRange.Sample sample = seed(range, true);
        sample.nowMs += 20;
        sample.rawPose[0] = Double.NaN;
        range.update(sample, true);
        assertFalse(range.isValid());
        assertFalse(range.isFeedAllowed());
        sample.nowMs += 20;
        sample.rawPose[0] = 0;
        sample.observation = new OdometryShotRange.Observation(sample.nowMs - 10, 30, Double.NaN, 0);
        range.update(sample, true);
        assertFalse(range.isValid());
    }

    @Test public void staleOrFutureObservationIsRejected() {
        for (double captureMs : new double[]{-200, 1000}) {
            OdometryShotRange range = new OdometryShotRange();
            OdometryShotRange.Sample sample = sample(20);
            sample.observation = new OdometryShotRange.Observation(captureMs, 30, 80, 0);
            range.update(sample, false);
            assertEquals(0, range.getPendingFrames());
        }
    }

    @Test public void anchorExpiresDespiteFreshOdometry() {
        OdometryShotRange range = new OdometryShotRange();
        OdometryShotRange.Sample sample = seed(range, true);
        sample.observation = null;
        for (int step = 0; step < 26; step++) {
            sample.nowMs += 100;
            range.update(sample, true);
        }
        assertFalse(range.isValid());
        assertFalse(range.isFeedAllowed());
    }

    @Test public void excessiveTravelExpiresAnchor() {
        OdometryShotRange range = new OdometryShotRange();
        OdometryShotRange.Sample sample = seed(range, false);
        sample.observation = null;
        for (int step = 0; step < 5; step++) {
            sample.nowMs += 100;
            sample.rawPose[0] += 8;
            range.update(sample, false);
        }
        assertFalse(range.isValid());
    }

    @Test public void driftBudgetGrowsWhileFrozenAndResetsOnDirectCorrection() {
        OdometryShotRange range = new OdometryShotRange();
        OdometryShotRange.Sample sample = seed(range, false);
        double initial = range.getUncertaintyIn();
        sample.nowMs += 100;
        sample.rawPose[0] = 5;
        sample.frozen = true;
        range.update(sample, false);
        assertTrue(range.getUncertaintyIn() > initial);
        sample.nowMs += 20;
        sample.frozen = false;
        sample.observation = new OdometryShotRange.Observation(sample.nowMs - 10, 30, 80, 0);
        range.update(sample, false);
        assertEquals(initial, range.getUncertaintyIn(), 1e-9);
    }

    @Test public void rangeBlockPreventsManualFeedDespiteBumpOverride() {
        SoloShotPlan plan = new SoloShotPlan();
        SoloShotPlan.Input input = new SoloShotPlan.Input();
        input.shooterEnabled = true;
        input.actualRpm = input.targetRpm = 3000;
        input.rangeFeedBlocked = true;
        assertFalse(plan.updateFeed(input, true, true));
        assertEquals("Odometry range invalid / settling", plan.getFeedReason());
    }

    @Test public void rangeBlockCannotClearAbortReleaseLatch() {
        SoloShotPlan plan = new SoloShotPlan();
        SoloShotPlan.Input input = new SoloShotPlan.Input();
        input.nowS = 1;
        input.dtS = .02;
        input.xIn = 56;
        input.yIn = 8;
        input.poseValid = input.rateValid = input.deviceReady = input.recorderOk = input.configOk = true;
        input.batteryV = 12;
        input.speedInPerS = 10;
        input.distanceIn = 24;
        input.cycles = 1;
        input.pattern = SoloShotPlan.Pattern.FORWARD_BACK;
        input.shooterEnabled = true;
        input.actualRpm = input.targetRpm = 3000;
        input.requestStart = true;
        plan.update(input);
        assertTrue(plan.isActive());
        input.nowS += .02;
        input.requestStart = false;
        input.cancel = true;
        plan.update(input);
        assertEquals(SoloShotPlan.State.ABORTED, plan.getState());
        input.rangeFeedBlocked = true;
        assertFalse(plan.updateFeed(input, true, true));
        input.rangeFeedBlocked = false;
        assertFalse(plan.updateFeed(input, true, true));
        assertFalse(plan.updateFeed(input, false, true));
        assertTrue(plan.updateFeed(input, true, true));
    }
}
