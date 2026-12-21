package org.firstinspires.ftc.teamcode.subsystems.turret;

/**
 * Bump protection for shooting (pure logic, no hardware). While the driver holds feed, the
 * feeder only runs while the turret is ON its aim point: the commanded target, which already
 * includes the motion and ball-flight leads, so this works while driving. A bump knocks the
 * turret off (position error 20-60 ticks in the 2026-12-18 logs); the feeder pauses until it is
 * back, then resumes by itself. It never waits for the robot to stop.
 *
 * Hysteresis: pauses past PAUSE_TICKS, resumes only after RESUME_LOOPS loops inside
 * RESUME_TICKS, so it doesn't chatter on the edge. Manual aim (auto-aim off) and the driver's
 * override always feed.
 */
public final class ShotGate {
    /**
     * Picked by replaying 2026-12-18 runs 200248/200848/201430: full-speed driving normally lags
     * 9-11 ticks (p90 21-39), bumps knock it 40-60. 25/15/350 caught every 40+ tick knock and
     * paused 0% of the strafing-shot runs. 2.10 ticks/deg: 25 = 12 deg, 15 = 7 deg.
     */
    public static final double PAUSE_TICKS = 25.0;
    public static final double RESUME_TICKS = 15.0;
    /** Turret speed vs the speed it should have (ticks/s); 350 = 167 deg/s: knocked, not tracking. */
    public static final double MAX_VELOCITY_MISMATCH_TPS = 350.0;
    public static final int RESUME_LOOPS = 2;

    private boolean onAim = true;
    private int goodLoops;
    private String reason = "";

    /**
     * @return true if the feeder may run this loop (only meaningful while feed is requested)
     */
    public boolean update(boolean autoAimEnabled, boolean override,
                          double positionErrorTicks, double turretVelocityTps, double targetVelocityTps) {
        if (!autoAimEnabled || override) {
            onAim = true;
            goodLoops = RESUME_LOOPS;
            reason = override ? "override" : "manual aim";
            return true;
        }
        double posErr = Math.abs(positionErrorTicks);
        double velErr = Math.abs(turretVelocityTps - targetVelocityTps);
        boolean finite = Double.isFinite(posErr) && Double.isFinite(velErr);
        if (onAim) {
            if (!finite || posErr > PAUSE_TICKS || velErr > MAX_VELOCITY_MISMATCH_TPS) {
                onAim = false;
                goodLoops = 0;
                reason = !finite ? "no aim" : posErr > PAUSE_TICKS ? "off aim" : "swinging";
            }
        } else {
            if (finite && posErr <= RESUME_TICKS && velErr <= MAX_VELOCITY_MISMATCH_TPS) {
                if (++goodLoops >= RESUME_LOOPS) {
                    onAim = true;
                    reason = "";
                }
            } else {
                goodLoops = 0;
            }
        }
        return onAim;
    }

    public boolean isOnAim() { return onAim; }
    /** Why feeding is paused ("" when it isn't). */
    public String getReason() { return onAim ? "" : reason; }
}
