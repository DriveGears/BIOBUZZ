package org.firstinspires.ftc.teamcode.subsystems.turret;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** ShotGate: feed only while the turret is on its aim point (bump protection). */
public class ShotGateTest {

    @Test
    public void onAimWhileTrackingAMovingTargetFeeds() {
        ShotGate g = new ShotGate();
        // Driving: turret 2 ticks behind, moving 300 tps as commanded.
        assertTrue(g.update(true, false, 11.0, 300, 250));  // typical full-speed lag
    }

    @Test
    public void bumpPausesThenResumesByItself() {
        ShotGate g = new ShotGate();
        assertTrue(g.update(true, false, 1, 0, 0));
        // Bump: 40 ticks off (2026-12-18 logs show 20-60).
        assertFalse(g.update(true, false, 40, -500, 0));
        assertFalse(g.update(true, false, 20, -200, 0));
        // Back inside resume band: needs RESUME_LOOPS loops.
        assertFalse(g.update(true, false, 10, 20, 0));
        assertTrue(g.update(true, false, 10, 10, 0));
    }

    @Test
    public void doesNotChatterOnTheEdge() {
        ShotGate g = new ShotGate();
        assertTrue(g.update(true, false, 24, 0, 0));           // inside pause band: keeps feeding
        assertFalse(g.update(true, false, 26, 0, 0));          // past pause: stops
        assertFalse(g.update(true, false, 20, 0, 0));          // between bands: stays paused
        assertFalse(g.update(true, false, 20, 0, 0));
    }

    @Test
    public void swingingFastPausesEvenIfPositionLooksClose() {
        ShotGate g = new ShotGate();
        assertFalse(g.update(true, false, 1, 500, 0));
    }

    @Test
    public void overrideAndManualAimAlwaysFeed() {
        ShotGate g = new ShotGate();
        assertTrue(g.update(true, true, 60, 900, 0));
        assertTrue(g.update(false, false, 60, 900, 0));
    }

    @Test
    public void missingAimDataPauses() {
        ShotGate g = new ShotGate();
        assertFalse(g.update(true, false, Double.NaN, 0, 0));
    }
}
