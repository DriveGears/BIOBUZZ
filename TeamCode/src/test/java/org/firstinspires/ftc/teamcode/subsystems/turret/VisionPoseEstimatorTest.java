package org.firstinspires.ftc.teamcode.subsystems.turret;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.subsystems.turret.HiveTagMap.HiveState;
import org.junit.Test;

/** Round trips: put the robot somewhere, compute what the camera would see, get the robot back. */
public class VisionPoseEstimatorTest {
    private static final double CAM_H = 15.0;
    private static final double PITCH = 35.0;
    private static final double EPS = 1e-6;

    /** tx/ty (deg) the camera would report for {@code id} with the robot at {@code pose}. */
    private static double[] view(int id, HiveState state, double[] pose, double turretDeg,
                                 double pivotFwd, double pivotLeft) {
        double h = pose[2];
        double camX = pose[0] + pivotFwd * Math.cos(h) - pivotLeft * Math.sin(h);
        double camY = pose[1] + pivotFwd * Math.sin(h) + pivotLeft * Math.cos(h);
        double[] tag = HiveTagMap.tagPose(id, state).position;
        double dx = tag[0] - camX;
        double dy = tag[1] - camY;
        double dz = tag[2] - CAM_H;
        double horiz = Math.hypot(dx, dy);
        double fieldAngle = Math.atan2(dy, dx);
        double bearing = Math.toDegrees(h - fieldAngle);           // positive = right
        double psi = Math.toRadians(bearing - turretDeg);           // relative to the camera's yaw
        double fwdH = horiz * Math.cos(psi);
        double right = horiz * Math.sin(psi);
        double p = Math.toRadians(PITCH);
        double optical = fwdH * Math.cos(p) + dz * Math.sin(p);
        double upCam = -fwdH * Math.sin(p) + dz * Math.cos(p);
        return new double[] {Math.toDegrees(Math.atan(right / optical)),
                Math.toDegrees(Math.atan(upCam / optical))};
    }

    private static VisionPoseEstimator.Result see(int[] ids, HiveState state, double[] pose,
                                                  double[] odo, double turret,
                                                  double pivotFwd, double pivotLeft) {
        double[] tx = new double[ids.length];
        double[] ty = new double[ids.length];
        for (int i = 0; i < ids.length; i++) {
            double[] a = view(ids[i], state, pose, turret, pivotFwd, pivotLeft);
            tx[i] = a[0];
            ty[i] = a[1];
        }
        return VisionPoseEstimator.estimate(ids, tx, ty, ids.length, turret, odo,
                CAM_H, PITCH, pivotFwd, pivotLeft);
    }

    @Test
    public void recoversRobotPositionFromOneCluster() {
        double[] pose = {60, 20, Math.toRadians(80)};
        VisionPoseEstimator.Result r = see(new int[] {30, 31, 32, 33}, HiveState.NEAR_UP,
                pose, pose, 5.0, 0, 0);
        assertTrue(r.valid);
        assertEquals(60, r.xIn, EPS);
        assertEquals(20, r.yIn, EPS);
        assertEquals(0, r.spreadIn, EPS);
        assertEquals(4, r.tagsUsed);
        assertEquals(HiveState.NEAR_UP, r.state);
    }

    @Test
    public void handlesTurretTurnedAndPivotOffset() {
        double[] pose = {40, 30, Math.toRadians(20)};
        VisionPoseEstimator.Result r = see(new int[] {30, 33}, HiveState.NEAR_UP,
                pose, pose, -55.0, 3.0, -1.5);
        assertTrue(r.valid);
        assertEquals(40, r.xIn, EPS);
        assertEquals(30, r.yIn, EPS);
    }

    @Test
    public void worksForTheBlueHiveAndFarCells() {
        double[] pose = {100, 120, Math.toRadians(-100)};
        VisionPoseEstimator.Result r = see(new int[] {38, 39, 40, 41}, HiveState.FAR_UP,
                pose, pose, 10.0, 0, 0);
        assertTrue(r.valid);
        assertEquals(100, r.xIn, EPS);
        assertEquals(120, r.yIn, EPS);
    }

    @Test
    public void picksTheTipStateCloserToOdometry() {
        double[] truth = {60, 20, Math.toRadians(80)};
        double[] odo = {63, 18, Math.toRadians(80)};       // odometry a few inches off
        VisionPoseEstimator.Result r = see(new int[] {30, 31, 32, 33}, HiveState.FAR_UP,
                truth, odo, 0.0, 0, 0);
        assertEquals(HiveState.FAR_UP, r.state);
        assertEquals(Math.hypot(3, 2), r.errorIn, EPS);
    }

    @Test
    public void outerTagsTellRaisedFromLowered() {
        double[] pose = {60, 25, Math.toRadians(85)};
        for (HiveState state : HiveState.values()) {
            double[] a = view(30, state, pose, 0, 0, 0);
            double[] b = view(33, state, pose, 0, 0, 0);
            Boolean raised = VisionPoseEstimator.raisedFromOuterTags(a[0], a[1], b[0], b[1], CAM_H, PITCH);
            assertEquals("30-33 sit on the near CELL", state == HiveState.NEAR_UP, raised);
            assertEquals(state, VisionPoseEstimator.stateFor(30, raised));
        }
        // Far CELL: raised means FAR_UP.
        assertEquals(HiveState.FAR_UP, VisionPoseEstimator.stateFor(35, true));
        assertEquals(HiveState.NEAR_UP, VisionPoseEstimator.stateFor(35, false));
    }

    @Test
    public void eachHiveUsesItsOwnTipState() {
        double[] pose = {72, 30, Math.toRadians(90)};
        int[] ids = {30, 31, 32, 33, 42, 43, 44, 45};
        double[] tx = new double[8], ty = new double[8];
        for (int i = 0; i < 8; i++) {
            HiveState s = ids[i] < 38 ? HiveState.NEAR_UP : HiveState.FAR_UP;   // red raised, blue lowered
            double[] a = view(ids[i], s, pose, 0, 0, 0);
            tx[i] = a[0];
            ty[i] = a[1];
        }
        VisionPoseEstimator.Result known = VisionPoseEstimator.estimate(HiveState.NEAR_UP,
                HiveState.FAR_UP, ids, tx, ty, 8, 0, pose, Double.NaN, Double.NaN, CAM_H, PITCH, 0, 0);
        assertEquals(72, known.xIn, EPS);
        assertEquals(30, known.yIn, EPS);
        assertEquals(0, known.spreadIn, EPS);
        // Unknown states: the combination closest to the reference wins, here the right one.
        VisionPoseEstimator.Result unknown = VisionPoseEstimator.estimate(null, null, ids, tx, ty, 8,
                0, new double[] {119, 30, Math.toRadians(90)}, 72, 30, CAM_H, PITCH, 0, 0);
        assertEquals(72, unknown.xIn, EPS);
        assertEquals(0, unknown.spreadIn, EPS);
    }

    @Test
    public void ignoresNonHiveTagsAndBadInput() {
        double[] pose = {60, 20, 0};
        assertFalse(VisionPoseEstimator.estimate(new int[] {12}, new double[] {0},
                new double[] {0}, 1, 0, pose, CAM_H, PITCH, 0, 0).valid);
        assertFalse(VisionPoseEstimator.estimate(new int[] {30}, new double[] {0},
                new double[] {0}, 1, 0, null, CAM_H, PITCH, 0, 0).valid);
        assertFalse(VisionPoseEstimator.estimate(new int[] {30}, new double[] {Double.NaN},
                new double[] {0}, 1, 0, pose, CAM_H, PITCH, 0, 0).valid);
        // Ray pointing below the horizon can't reach a tag above the camera.
        assertFalse(VisionPoseEstimator.estimate(new int[] {30}, new double[] {0},
                new double[] {-60}, 1, 0, pose, CAM_H, PITCH, 0, 0).valid);
    }

    @Test
    public void medianIgnoresOneBadTag() {
        double[] pose = {60, 20, Math.toRadians(80)};
        int[] ids = {30, 31, 32, 33};
        double[] tx = new double[4];
        double[] ty = new double[4];
        for (int i = 0; i < 4; i++) {
            double[] a = view(ids[i], HiveState.NEAR_UP, pose, 0, 0, 0);
            tx[i] = a[0];
            ty[i] = a[1];
        }
        tx[2] += 15;   // one wildly wrong detection
        VisionPoseEstimator.Result r = VisionPoseEstimator.estimate(ids, tx, ty, 4, 0, pose,
                CAM_H, PITCH, 0, 0);
        assertEquals(60, r.xIn, 2.0);
        assertEquals(20, r.yIn, 2.0);
        assertTrue(r.spreadIn > 5);
    }
}
