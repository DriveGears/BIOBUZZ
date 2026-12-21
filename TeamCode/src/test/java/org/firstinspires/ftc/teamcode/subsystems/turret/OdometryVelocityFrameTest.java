package org.firstinspires.ftc.teamcode.subsystems.turret;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.hardware.Hardware;
import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;
import org.objenesis.ObjenesisStd;

import java.lang.reflect.Field;
import java.lang.reflect.Method;

public class OdometryVelocityFrameTest {
    private boolean previousConversion;
    private boolean previousOdometryFusion;

    @Before
    public void setUp() {
        previousConversion = turretSubsystem.ODOMETRY_FIELD_VELOCITY_CONVERSION_ENABLED;
        previousOdometryFusion = turretSubsystem.ODOMETRY_FUSION_ENABLED;
        turretSubsystem.ODOMETRY_FIELD_VELOCITY_CONVERSION_ENABLED = true;
        turretSubsystem.ODOMETRY_FUSION_ENABLED = true;
    }

    @After
    public void restoreSettings() {
        turretSubsystem.ODOMETRY_FIELD_VELOCITY_CONVERSION_ENABLED = previousConversion;
        turretSubsystem.ODOMETRY_FUSION_ENABLED = previousOdometryFusion;
    }

    @Test
    public void cardinalHeadingsRotateFieldVelocityIntoRobotCoordinates() {
        assertArrayEquals(new double[]{10, 0}, TurretMath.fieldVelocityToRobot(10, 0, 0), 1e-9);
        assertArrayEquals(new double[]{0, -10}, TurretMath.fieldVelocityToRobot(10, 0, Math.PI / 2), 1e-9);
        assertArrayEquals(new double[]{-10, 0}, TurretMath.fieldVelocityToRobot(10, 0, Math.PI), 1e-9);
        assertArrayEquals(new double[]{0, 10}, TurretMath.fieldVelocityToRobot(10, 0, -Math.PI / 2), 1e-9);
    }

    @Test
    public void forwardLeftReverseAndDiagonalMotionAreHeadingIndependent() {
        double[][] motions = {{16, 0}, {0, 12}, {-16, 0}, {0, -12}, {8, -9}};
        for (double headingDeg = -540; headingDeg <= 540; headingDeg += 15) {
            double headingRad = Math.toRadians(headingDeg);
            for (double[] motion : motions) {
                double fieldX = motion[0] * Math.cos(headingRad) - motion[1] * Math.sin(headingRad);
                double fieldY = motion[0] * Math.sin(headingRad) + motion[1] * Math.cos(headingRad);
                double[] converted = TurretMath.fieldVelocityToRobot(fieldX, fieldY, headingRad);
                assertArrayEquals(motion, converted, 1e-9);
                assertEquals(Math.hypot(fieldX, fieldY), Math.hypot(converted[0], converted[1]), 1e-9);
            }
        }
    }

    @Test
    public void invalidInputsDoNotBecomeValidZeroMotion() {
        for (double invalid : new double[]{Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            for (double[] input : new double[][]{{invalid, 1, 0}, {1, invalid, 0}, {1, 1, invalid}}) {
                double[] converted = TurretMath.fieldVelocityToRobot(input[0], input[1], input[2]);
                assertTrue(Double.isNaN(converted[0]));
                assertTrue(Double.isNaN(converted[1]));
            }
        }
    }

    @Test
    public void trackerConvertsCurrentHeadingAndRetainsRawVelocity() throws Exception {
        for (double headingDeg : new double[]{0, 90, 180, -90}) {
            FakePinpoint pinpoint = pinpoint(10, 4, Math.toRadians(headingDeg));
            OdometryTracker tracker = tracker(pinpoint);
            assertTrue(tracker.isPoseValid());
            assertTrue(tracker.isRateValid());
            assertTrue(tracker.isFieldVelocityConversionApplied());
            assertTrue(tracker.isMotionActive());
            assertEquals(10, tracker.getRawFieldVelocityXInPerSec(), 1e-9);
            assertEquals(4, tracker.getRawFieldVelocityYInPerSec(), 1e-9);
            double[] expected = TurretMath.fieldVelocityToRobot(10, 4, pinpoint.headingRad);
            assertEquals(turretSubsystem.ODOMETRY_FORWARD_SIGN * expected[0], tracker.getForwardVelocityInPerSec(), 1e-9);
            assertEquals(turretSubsystem.ODOMETRY_LEFT_SIGN * expected[1], tracker.getLeftVelocityInPerSec(), 1e-9);
            assertEquals(56, tracker.getRawFieldXIn(), 1e-9);
            assertEquals(8, tracker.getRawFieldYIn(), 1e-9);
        }
    }

    @Test
    public void rollbackRestoresOldVelocityInterpretationAndIsInSnapshot() throws Exception {
        turretSubsystem.ODOMETRY_FIELD_VELOCITY_CONVERSION_ENABLED = false;
        OdometryTracker tracker = tracker(pinpoint(10, 4, Math.PI / 2));
        assertEquals(10 * turretSubsystem.ODOMETRY_FORWARD_SIGN, tracker.getForwardVelocityInPerSec(), 1e-9);
        assertEquals(4 * turretSubsystem.ODOMETRY_LEFT_SIGN, tracker.getLeftVelocityInPerSec(), 1e-9);
        assertFalse(tracker.isFieldVelocityConversionApplied());
        assertEquals("false", TurretConfigSnapshot.build().get("turret.ODOMETRY_FIELD_VELOCITY_CONVERSION_ENABLED"));
    }

    @Test
    public void invalidHeadingOrVelocityDisablesMotionPrediction() throws Exception {
        for (FakePinpoint pinpoint : new FakePinpoint[]{pinpoint(10, 4, Double.NaN),
                pinpoint(Double.NaN, 4, Math.PI / 2), pinpoint(10, Double.POSITIVE_INFINITY, 0)}) {
            OdometryTracker tracker = tracker(pinpoint);
            assertFalse(tracker.isRateValid());
            assertFalse(tracker.isMotionActive());
        }
    }

    @Test
    public void actualTranslationPredictionMatchesPositionDerivativeForFrontRearAndSideTargets() throws Exception {
        double[][] motions = {{16, 0}, {0, 12}, {-16, 0}, {0, -12}, {8, -9}};
        for (double headingDeg = -180; headingDeg <= 180; headingDeg += 30) {
            double headingRad = Math.toRadians(headingDeg);
            for (double[] motion : motions) {
                double fieldXVelocity = motion[0] * Math.cos(headingRad) - motion[1] * Math.sin(headingRad);
                double fieldYVelocity = motion[0] * Math.sin(headingRad) + motion[1] * Math.cos(headingRad);
                OdometryTracker tracker = tracker(pinpoint(fieldXVelocity, fieldYVelocity, headingRad));
                for (double bearingDeg : new double[]{0, 90, -90, 179.9, -179.9, 180}) {
                    double[] pose = tracker.currentPose();
                    double[] target = TurretMath.fieldPointFromBearing(pose, bearingDeg, 80);
                    double stepSeconds = 0.001;
                    double[] before = {pose[0] - fieldXVelocity * stepSeconds,
                            pose[1] - fieldYVelocity * stepSeconds, pose[2]};
                    double[] after = {pose[0] + fieldXVelocity * stepSeconds,
                            pose[1] + fieldYVelocity * stepSeconds, pose[2]};
                    double beforeBearing = TurretMath.bearingDistanceTo(before, target[0], target[1])[0];
                    double afterBearing = TurretMath.bearingDistanceTo(after, target[0], target[1])[0];
                    double derivative = TurretMath.wrapDeg(afterBearing - beforeBearing) / (2 * stepSeconds);
                    assertEquals("heading=" + headingDeg + " bearing=" + bearingDeg,
                            derivative, translationRate(tracker, bearingDeg, 80), 1e-5);
                }
            }
        }
    }

    @Test
    public void rearBearingRepresentationChangeDoesNotCommandAnUnwind() {
        SoftLimits limits = new SoftLimits();
        // Start where the turret would actually be aiming at a 179-degree bearing under the
        // current soft limits (MIN/MAX_TURRET_TICKS): on a reachable equivalent, or held at a stop.
        double previous = limits.resolveTarget(
                turretSubsystem.AIM_DIRECTION_SIGN * TurretMath.calibratedAimBearingDeg(
                        TurretMath.wrapDeg(179), turretSubsystem.AIM_ANGLE_SCALE, turretSubsystem.AIM_OFFSET_DEG)
                        * turretSubsystem.TICKS_PER_DEGREE,
                0);
        for (double bearing = 179; bearing <= 181; bearing += 0.1) {
            double requested = turretSubsystem.AIM_DIRECTION_SIGN * TurretMath.calibratedAimBearingDeg(
                    TurretMath.wrapDeg(bearing), turretSubsystem.AIM_ANGLE_SCALE, turretSubsystem.AIM_OFFSET_DEG)
                    * turretSubsystem.TICKS_PER_DEGREE;
            double resolved = limits.resolveTarget(requested, previous);
            assertTrue("continuous rear target", Math.abs(resolved - previous) < 1);
            assertTrue(resolved >= turretSubsystem.MIN_TURRET_TICKS && resolved <= turretSubsystem.MAX_TURRET_TICKS);
            previous = resolved;
        }
    }

    private static FakePinpoint pinpoint(double fieldXVelocity, double fieldYVelocity, double headingRad) {
        FakePinpoint pinpoint = new ObjenesisStd().newInstance(FakePinpoint.class);
        pinpoint.fieldXVelocity = fieldXVelocity;
        pinpoint.fieldYVelocity = fieldYVelocity;
        pinpoint.headingRad = headingRad;
        return pinpoint;
    }

    private static OdometryTracker tracker(FakePinpoint pinpoint) throws Exception {
        Hardware hardware = new ObjenesisStd().newInstance(Hardware.class);
        Field driver = Hardware.class.getDeclaredField("odo");
        driver.setAccessible(true);
        driver.set(hardware, pinpoint);
        OdometryTracker tracker = new OdometryTracker(hardware, new ElapsedTime(), message -> { });
        tracker.update(0);
        return tracker;
    }

    private static double translationRate(OdometryTracker tracker, double bearingDeg, double distanceIn) throws Exception {
        FieldTargetFusion fusion = new FieldTargetFusion(tracker, null, null, null, message -> { });
        Field bearing = FieldTargetFusion.class.getDeclaredField("bearingDeg");
        bearing.setAccessible(true);
        bearing.setDouble(fusion, bearingDeg);
        Field distance = FieldTargetFusion.class.getDeclaredField("distanceIn");
        distance.setAccessible(true);
        distance.setDouble(fusion, distanceIn);
        Method rate = FieldTargetFusion.class.getDeclaredMethod("odometryTranslationRateDegPerSec");
        rate.setAccessible(true);
        return (double) rate.invoke(fusion);
    }

    private static final class FakePinpoint extends GoBildaPinpointDriver {
        private double fieldXVelocity;
        private double fieldYVelocity;
        private double headingRad;

        private FakePinpoint() {
            super(null, false);
        }

        @Override public void update() { }
        @Override public DeviceStatus getDeviceStatus() { return DeviceStatus.READY; }
        @Override public double getPosX(DistanceUnit unit) { return 56; }
        @Override public double getPosY(DistanceUnit unit) { return 8; }
        @Override public double getVelX(DistanceUnit unit) { return fieldXVelocity; }
        @Override public double getVelY(DistanceUnit unit) { return fieldYVelocity; }
        @Override public double getHeading(AngleUnit unit) { return headingRad; }
        @Override public double getHeadingVelocity(UnnormalizedAngleUnit unit) { return 0; }
    }
}
