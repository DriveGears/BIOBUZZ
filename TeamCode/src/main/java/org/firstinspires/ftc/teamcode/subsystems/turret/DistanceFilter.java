package org.firstinspires.ftc.teamcode.subsystems.turret;

import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.DISTANCE_RESEED_CONFIRM_FRAMES;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.DISTANCE_RESEED_MATCH_IN;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.MAX_DISTANCE_IN;

/**
 * Shooter range from the selected target tags: median + low-pass, outlier
 * confirmation, and a short freeze while a ball is fed (the shot shakes the camera).
 */
public final class DistanceFilter {
    private static final long HOLD_AFTER_TARGET_LOSS_MS = 350;
    private static final double DISTANCE_FILTER_ALPHA = 0.25;
    /** Hold the last trusted range while a ball/transfer can shake or block the camera. */
    private static final double DISTANCE_SHOT_FREEZE_MS = 300.0;
    /** A stationary robot cannot physically change range this far between vision frames. */
    private static final double STATIONARY_DISTANCE_OUTLIER_IN = 12.0;
    /** Even at full drive speed, a larger frame-to-frame jump is a bad edge-tag reading. */
    private static final double MOVING_DISTANCE_OUTLIER_IN = 40.0;

    private final TurretEvents events;
    private final double[] history = new double[5];
    private int historyCount;
    private double filteredIn;
    private double pendingIn = Double.NaN;
    private int pendingFrames;
    private double rawIn = Double.NaN;
    private boolean initialized;
    private double lastTransferFeedMs = -1;
    private boolean frozenAfterShot;

    public DistanceFilter(TurretEvents events) {
        this.events = events;
    }

    /** Call every loop before vision; transferFeeding = the transfer motor is pushing a ball. */
    public void updateShotFreeze(double nowMs, boolean transferFeeding) {
        if (transferFeeding) lastTransferFeedMs = nowMs;
        frozenAfterShot = lastTransferFeedMs >= 0
                && nowMs - lastTransferFeedMs < DISTANCE_SHOT_FREEZE_MS;
    }

    /** Adds one measured range from a new frame of the selected target CELL. */
    public void update(double measuredDistanceIn, boolean robotStopped,
                       double targetAgeBeforeFrameMs) {
        rawIn = measuredDistanceIn;
        if (measuredDistanceIn <= 0 || measuredDistanceIn >= MAX_DISTANCE_IN) {
            clearPending();
            return;
        }

        // Do not allow shot vibration or a ball crossing the image to change RPM.
        // The existing median history is preserved and resumes after the short hold.
        if (frozenAfterShot) {
            clearPending();
            return;
        }

        // If vision was absent while the robot crossed the field, the old close
        // samples are no longer relevant. Re-seed from the newly reacquired CELL
        // instead of letting the stationary outlier guard lock in the old 2900-RPM range.
        if (targetAgeBeforeFrameMs > HOLD_AFTER_TARGET_LOSS_MS) {
            historyCount = 0;
            initialized = false;
            clearPending();
        }

        // Reject a bad pose/vertical-angle result before it contaminates the median history.
        // Cluster switches reset initialized, so a real jump to the other CELL still
        // seeds immediately instead of being compared with the previous CELL's range.
        double outlierLimitIn = robotStopped
                ? STATIONARY_DISTANCE_OUTLIER_IN : MOVING_DISTANCE_OUTLIER_IN;
        if (initialized && Math.abs(measuredDistanceIn - filteredIn) > outlierLimitIn) {
            boolean matchesPending = Double.isFinite(pendingIn)
                    && Math.abs(measuredDistanceIn - pendingIn)
                    <= Math.max(0, DISTANCE_RESEED_MATCH_IN);
            if (!matchesPending) {
                pendingIn = measuredDistanceIn;
                pendingFrames = 1;
            } else {
                pendingFrames++;
                double gain = 1.0 / pendingFrames;
                pendingIn += gain * (measuredDistanceIn - pendingIn);
            }
            if (pendingFrames < Math.max(1, DISTANCE_RESEED_CONFIRM_FRAMES)) {
                return;
            }

            double previousIn = filteredIn;
            filteredIn = pendingIn;
            historyCount = 1;
            history[0] = filteredIn;
            initialized = true;
            clearPending();
            events.event(String.format(java.util.Locale.US,
                    "DISTANCE_RESEED_CONFIRMED old=%.1f new=%.1f", previousIn, filteredIn));
            return;
        }

        clearPending();

        double median = TurretMath.addAndMedian(history, historyCount, measuredDistanceIn);
        historyCount = Math.min(historyCount + 1, history.length);

        if (!initialized) {
            filteredIn = median;
            initialized = true;
        } else {
            filteredIn += DISTANCE_FILTER_ALPHA * (median - filteredIn);
        }
    }

    /** Forget all samples (new target, re-zero, alliance change). */
    public void reset() {
        historyCount = 0;
        initialized = false;
        clearPending();
        rawIn = Double.NaN;
    }

    private void clearPending() {
        pendingIn = Double.NaN;
        pendingFrames = 0;
    }

    public double getFilteredIn() { return filteredIn; }
    public double getRawIn() { return rawIn; }
    public double getPendingIn() { return pendingIn; }
    public int getPendingFrames() { return pendingFrames; }
    public boolean isInitialized() { return initialized; }
    public boolean isFrozenAfterShot() { return frozenAfterShot; }
}
