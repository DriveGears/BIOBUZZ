package org.firstinspires.ftc.teamcode.subsystems.turret;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.subsystems.turret.HiveTagMap.HiveState;
import org.firstinspires.ftc.teamcode.subsystems.turret.HiveTagMap.TagPose;
import org.junit.Test;

/** HIVE AprilTag map checked against the competition manual (TU13) numbers. */
public class HiveTagMapTest {
    private static final double EPS = 1e-9;

    @Test
    public void onlyHiveTagsHavePoses() {
        for (int id = 25; id <= 50; id++) {
            TagPose pose = HiveTagMap.tagPose(id, HiveState.NEAR_UP);
            if (id >= 30 && id <= 45) assertNotNull("id " + id, pose);
            else assertNull("id " + id, pose);
        }
    }

    @Test
    public void outerTagsAreThirteenInchesApartInBothStates() {
        for (HiveState state : HiveState.values()) {
            for (int first = 30; first <= 42; first += 4) {
                double[] a = HiveTagMap.tagPose(first, state).position;
                double[] b = HiveTagMap.tagPose(first + 3, state).position;
                assertEquals("cluster " + first, 13.0, distance(a, b), EPS);
            }
        }
    }

    @Test
    public void tagIdOrderMatchesPracticeField() {
        // Near CELLS (checked 12-17): IDs increase in +X. Far CELLS: IDs increase in -X.
        assertTrue(x(30) < x(31) && x(31) < x(32) && x(32) < x(33));
        assertTrue(x(42) < x(43) && x(43) < x(44) && x(44) < x(45));
        assertTrue(x(37) < x(36) && x(36) < x(35) && x(35) < x(34));
        assertTrue(x(41) < x(40) && x(40) < x(39) && x(39) < x(38));
        // Pedro frame: red toward x = 0; 30-33 / 42-45 on the near (y < 72) CELLS.
        assertTrue(x(30) < 72 && x(42) > 72);
        assertTrue(y(30) < 72 && y(42) < 72 && y(34) > 72 && y(38) > 72);
    }

    @Test
    public void hivesAre25Point5InchesApart() {
        double redCenter = (x(30) + x(33)) / 2;
        double blueCenter = (x(42) + x(45)) / 2;
        assertEquals(25.5, blueCenter - redCenter, EPS);
    }

    @Test
    public void raisedCellIsHigherAndTippingIsRigid() {
        TagPose raised = HiveTagMap.tagPose(31, HiveState.NEAR_UP);
        TagPose lowered = HiveTagMap.tagPose(31, HiveState.FAR_UP);
        assertTrue(raised.position[2] > lowered.position[2]);
        // Tipping only rotates about the pivot: distance to the pivot axis never changes.
        assertEquals(pivotDistance(raised), pivotDistance(lowered), EPS);
        assertEquals(raised.position[0], lowered.position[0], EPS);
    }

    @Test
    public void lowestPointMatchesManualAndHeightsAreSane() {
        // The estimate is built so the lowered CELL's outer edge sits at 30.6 in.
        double[] edge = HiveTagMap.rotate(-HiveTagMap.HIVE_LENGTH_IN / 2,
                -HiveTagMap.CLUSTER_BELOW_PIVOT_IN, Math.toRadians(HiveTagMap.TILT_DEG));
        assertEquals(30.6, HiveTagMap.PIVOT_HEIGHT_IN + edge[1], EPS);
        for (int id = 30; id <= 45; id++) {
            for (HiveState state : HiveState.values()) {
                double z = HiveTagMap.tagPose(id, state).position[2];
                assertTrue("id " + id + " z " + z, z > 30.6 && z < 65.6);
            }
        }
    }

    @Test
    public void tagsFaceDownTiltedThirtyDegrees() {
        for (int id = 30; id <= 45; id++) {
            for (HiveState state : HiveState.values()) {
                TagPose pose = HiveTagMap.tagPose(id, state);
                assertEquals(1.0, length(pose.normal), EPS);
                assertEquals(1.0, length(pose.up), EPS);
                assertEquals(0.0, dot(pose.normal, pose.up), EPS);
                // Angle between the face direction and straight down is the tilt.
                assertEquals(Math.cos(Math.toRadians(30)), -pose.normal[2], EPS);
            }
        }
    }

    @Test
    public void hiveIsCentredOnThePedroField() {
        double redPivotX = (x(30) + x(33)) / 2;
        double bluePivotX = (x(42) + x(45)) / 2;
        assertEquals(72.0, (redPivotX + bluePivotX) / 2, EPS);
        double nearRaisedY = HiveTagMap.tagPose(31, HiveState.NEAR_UP).position[1];
        double farRaisedY = HiveTagMap.tagPose(35, HiveState.FAR_UP).position[1];
        assertEquals(72.0, (nearRaisedY + farRaisedY) / 2, EPS);
    }

    @Test
    public void redAndBlueAreMirrorImagesInX() {
        for (HiveState state : HiveState.values()) {
            for (int i = 0; i < 4; i++) {
                double[] red = HiveTagMap.tagPose(30 + i, state).position;
                double[] blue = HiveTagMap.tagPose(42 + 3 - i, state).position;
                assertEquals(144.0 - red[0], blue[0], EPS);
                assertEquals(red[1], blue[1], EPS);
                assertEquals(red[2], blue[2], EPS);
            }
        }
    }

    private static double x(int id) {
        return HiveTagMap.tagPose(id, HiveState.NEAR_UP).position[0];
    }

    private static double y(int id) {
        return HiveTagMap.tagPose(id, HiveState.NEAR_UP).position[1];
    }

    private static double pivotDistance(TagPose pose) {
        return Math.hypot(pose.position[1] - HiveTagMap.FIELD_CENTER_IN,
                pose.position[2] - HiveTagMap.PIVOT_HEIGHT_IN);
    }

    private static double distance(double[] a, double[] b) {
        return Math.sqrt(Math.pow(a[0] - b[0], 2) + Math.pow(a[1] - b[1], 2)
                + Math.pow(a[2] - b[2], 2));
    }

    private static double length(double[] v) {
        return Math.sqrt(dot(v, v));
    }

    private static double dot(double[] a, double[] b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }
}
