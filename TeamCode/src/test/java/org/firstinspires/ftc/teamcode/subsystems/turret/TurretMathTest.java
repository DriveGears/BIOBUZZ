package org.firstinspires.ftc.teamcode.subsystems.turret;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem;
import org.junit.Test;

/** Turret field geometry and filters (pure, no hardware). */
public class TurretMathTest {

    @Test
    public void fieldPointAndBearingAreInverses() {
        double[][] poses = {{0, 0, 0}, {56, 8, Math.toRadians(30)}, {-40, 70, Math.toRadians(-135)}};
        for (double[] pose : poses) {
            for (double bearing = -170; bearing <= 170; bearing += 20) {
                double[] point = TurretMath.fieldPointFromBearing(pose, bearing, 80.0);
                double[] back = TurretMath.bearingDistanceTo(pose, point[0], point[1]);
                assertEquals("bearing", bearing, back[0], 1e-9);
                assertEquals("distance", 80.0, back[1], 1e-9);
            }
        }
    }

    @Test
    public void equivalentRevolutionDetectsWholeTurns() {
        double rev = turretSubsystem.TURRET_TICKS_PER_REVOLUTION;
        assertTrue(TurretMath.isEquivalentRevolution(100, 100 + rev));
        assertTrue(TurretMath.isEquivalentRevolution(100, 100 - 2 * rev));
        assertFalse(TurretMath.isEquivalentRevolution(100, 100 + rev / 2));
        assertFalse(TurretMath.isEquivalentRevolution(100, Double.NaN));
    }

    @Test
    public void calibratedBearingWithUnitScaleOnlyAddsOffset() {
        for (double b = -350; b <= 350; b += 25) {
            assertEquals(b + 1.5, TurretMath.calibratedAimBearingDeg(b, 1.0, 1.5), 1e-9);
        }
    }

    @Test
    public void calibratedBearingBiasIsMirroredAndZeroAtFrontAndRear() {
        assertEquals(0.0, TurretMath.calibratedAimBearingDeg(0, 1.1, 0), 1e-9);
        assertEquals(180.0, TurretMath.calibratedAimBearingDeg(180, 1.1, 0), 1e-9);
        assertEquals(99.0, TurretMath.calibratedAimBearingDeg(90, 1.1, 0), 1e-9);
        assertEquals(-99.0, TurretMath.calibratedAimBearingDeg(-90, 1.1, 0), 1e-9);
    }

    @Test
    public void addAndMedianUsesOnlyFilledSamples() {
        double[] history = new double[5];
        assertEquals(10.0, TurretMath.addAndMedian(history, 0, 10.0), 0.0);
        assertEquals(30.0, TurretMath.addAndMedian(history, 1, 30.0), 0.0);  // median of {30, 10}
        assertEquals(20.0, TurretMath.addAndMedian(history, 2, 20.0), 0.0);  // {20, 30, 10}
        assertEquals(30.0, TurretMath.addAndMedian(history, 3, 1000.0), 0.0); // one outlier ignored
    }

    @Test
    public void clampKeepsValueInRange() {
        assertEquals(1.0, TurretMath.clamp(5, -1, 1), 0.0);
        assertEquals(-1.0, TurretMath.clamp(-5, -1, 1), 0.0);
        assertEquals(0.3, TurretMath.clamp(0.3, -1, 1), 0.0);
    }

    @Test
    public void tagIdsMapToClusters() {
        assertEquals(30, TagGeometry.clusterFirstIdForTag(33));
        assertEquals(42, TagGeometry.clusterFirstIdForTag(45));
        assertEquals(-1, TagGeometry.clusterFirstIdForTag(29));
        assertEquals(3, TagGeometry.clusterSlotForFirstId(42));
        assertEquals(-1, TagGeometry.clusterSlotForFirstId(41));
        assertEquals(2, TagGeometry.indexOfTag(40, 38));
        assertEquals(-1, TagGeometry.indexOfTag(42, 38));
    }
}
