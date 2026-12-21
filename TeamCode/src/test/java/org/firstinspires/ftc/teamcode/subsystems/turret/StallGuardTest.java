package org.firstinspires.ftc.teamcode.subsystems.turret;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

/** Near-target stall guard: stops pushing a stuck turret, retries when the target moves. */
public class StallGuardTest {
    private static final double TIMEOUT = turretSubsystem.NEAR_TARGET_STALL_TIMEOUT_MS;
    private static final double RETRY = turretSubsystem.NEAR_TARGET_STALL_RETRY_DELTA_TICKS;
    private final List<String> events = new ArrayList<>();
    private final StallGuard guard = new StallGuard(events::add);

    /** 5 ticks from target, not moving, target not moving. */
    private boolean stuckAt(double nowMs, double target) {
        return guard.update(5.0, target, 0, 0, nowMs, 0);
    }

    @Test
    public void holdsOnlyAfterTheTimeout() {
        assertFalse(stuckAt(0, 100));
        assertFalse(stuckAt(TIMEOUT - 1, 100));
        assertTrue(stuckAt(TIMEOUT, 100));
        assertTrue(guard.isHolding());
        assertEquals(1, events.size());
        assertTrue(events.get(0).startsWith("NEAR_TARGET_STALL_HOLD"));
        assertTrue(stuckAt(TIMEOUT + 1000, 100));
    }

    @Test
    public void aMovedTargetReleasesTheHold() {
        stuckAt(0, 100);
        assertTrue(stuckAt(TIMEOUT, 100));
        assertFalse(stuckAt(TIMEOUT + 10, 100 + RETRY));
        assertFalse(guard.isHolding());
    }

    @Test
    public void movingOrFarFromTargetIsNeverAStall() {
        for (double t = 0; t <= 3 * TIMEOUT; t += 50) {
            assertFalse(guard.update(5.0, 100, 0, 50.0, t, 0));   // turret moving
            assertFalse(guard.update(40.0, 100, 0, 0, t, 0));     // far from target
            assertFalse(guard.update(1.0, 100, 0, 0, t, 0));      // inside tolerance
        }
        assertTrue(events.isEmpty());
    }
}
