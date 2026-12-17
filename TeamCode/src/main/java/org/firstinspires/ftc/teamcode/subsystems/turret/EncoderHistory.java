package org.firstinspires.ftc.teamcode.subsystems.turret;

import java.util.ArrayDeque;
import java.util.Deque;
import java.util.function.IntSupplier;

/** Recent turret encoder samples, so a camera frame can be matched to where the turret was. */
public final class EncoderHistory {
    private static final double ENCODER_HISTORY_MS = 400.0;

    private final Deque<double[]> samples = new ArrayDeque<>();
    /** Live encoder read, used only when no sample has been saved yet. */
    private final IntSupplier liveTicks;

    public EncoderHistory(IntSupplier liveTicks) {
        this.liveTicks = liveTicks;
    }

    public void save(double nowMs, int ticks) {
        samples.addLast(new double[]{nowMs, ticks});
        while (!samples.isEmpty()
                && nowMs - samples.peekFirst()[0] > ENCODER_HISTORY_MS) {
            samples.removeFirst();
        }
    }

    /** Interpolated encoder ticks at a past time. */
    public double ticksAt(double timeMs) {
        double[] previous = null;
        for (double[] sample : samples) {
            if (sample[0] >= timeMs) {
                if (previous == null) return sample[1];
                double spanMs = Math.max(sample[0] - previous[0], 0.001);
                double fraction = (timeMs - previous[0]) / spanMs;
                return previous[1] + fraction * (sample[1] - previous[1]);
            }
            previous = sample;
        }
        return previous == null ? liveTicks.getAsInt() : previous[1];
    }

    public void clear() {
        samples.clear();
    }
}
