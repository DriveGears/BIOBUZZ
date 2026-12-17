package org.firstinspires.ftc.teamcode.subsystems.turret;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class PoseFusionFilterTest {
    private final PoseFusionFilter.Params p = new PoseFusionFilter.Params();

    @Test
    public void firstVisionPoseSeedsTheCorrection() {
        PoseFusionFilter f = new PoseFusionFilter();
        f.predict(56, 8, 0, p);
        assertFalse(f.isSeeded());
        assertTrue(Double.isNaN(f.fusedX(56)));
        // Robot really started in the corner: odometry 47 in too far toward blue.
        assertTrue(f.update(9, 8, 56, 8, 0, 0, p));
        assertEquals(9, f.fusedX(56), 1e-9);
        assertEquals(8, f.fusedY(8), 1e-9);
    }

    @Test
    public void correctionFollowsOdometryMotion() {
        PoseFusionFilter f = new PoseFusionFilter();
        f.predict(56, 8, 0, p);
        f.update(9, 8, 56, 8, 0, 0, p);
        f.predict(80, 30, 1000, p);   // odometry says the robot moved (+24, +22)
        assertEquals(33, f.fusedX(80), 1e-9);
        assertEquals(30, f.fusedY(30), 1e-9);
    }

    @Test
    public void trustsVisionMuchMoreThanOdometryAfterDriving() {
        PoseFusionFilter f = new PoseFusionFilter();
        f.predict(0, 0, 0, p);
        f.update(0, 0, 0, 0, 0, 0, p);
        // Drive 200 in: odometry drift sigma ~ 10 in, vision 3 in.
        for (int i = 1; i <= 200; i++) f.predict(i, 0, i * 20, p);
        f.update(205, 0, 200, 0, 0, 0, p);    // vision says 5 in further
        assertTrue("moved most of the way to vision", f.fusedX(200) > 204.0);
    }

    @Test
    public void usesOdometryAtCaptureTimeNotNow() {
        PoseFusionFilter f = new PoseFusionFilter();
        f.predict(0, 0, 0, p);
        f.update(10, 0, 0, 0, 0, 0, p);   // correction +10
        f.predict(30, 0, 100, p);         // robot drove 30 in since that frame
        // A late frame taken when odometry read 20: vision 30 -> correction still +10.
        f.update(30, 0, 20, 0, 0, 0, p);
        assertEquals(40, f.fusedX(30), 0.01);
    }

    @Test
    public void oneWildFrameIsHeldBack() {
        PoseFusionFilter f = new PoseFusionFilter();
        f.predict(0, 0, 0, p);
        f.update(0, 0, 0, 0, 0, 0, p);
        assertFalse(f.update(60, 0, 0, 0, 0, 0, p));
        assertEquals(0, f.fusedX(0), 1e-9);
        assertEquals(1, f.getRejected());
    }

    @Test
    public void consistentDisagreementReseeds() {
        PoseFusionFilter f = new PoseFusionFilter();
        f.predict(0, 0, 0, p);
        f.update(0, 0, 0, 0, 0, 0, p);
        for (int i = 0; i < p.reseedFrames - 1; i++) assertFalse(f.update(40, 0, 0, 0, 0, 0, p));
        assertTrue(f.update(40, 0, 0, 0, 0, 0, p));
        assertEquals(40, f.fusedX(0), 1e-9);
        assertEquals(1, f.getReseeds());
    }

    @Test
    public void skipsVisionWhileTurningFast() {
        PoseFusionFilter f = new PoseFusionFilter();
        f.predict(0, 0, 0, p);
        assertFalse(f.update(5, 5, 0, 0, 0, 400, p));
        assertFalse(f.isSeeded());
    }

    @Test
    public void tagDisagreementLowersTrust() {
        PoseFusionFilter tight = new PoseFusionFilter(), loose = new PoseFusionFilter();
        for (PoseFusionFilter f : new PoseFusionFilter[] {tight, loose}) {
            f.predict(0, 0, 0, p);
            f.update(0, 0, 0, 0, 0, 0, p);
            for (int i = 1; i <= 100; i++) f.predict(i, 0, i * 20, p);
        }
        tight.update(104, 0, 100, 0, 0, 0, p);
        loose.update(104, 0, 100, 0, 12, 0, p);
        assertTrue(tight.fusedX(100) - 100 > loose.fusedX(100) - 100);
    }
}
