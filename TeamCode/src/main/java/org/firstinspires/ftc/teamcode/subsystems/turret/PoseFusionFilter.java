package org.firstinspires.ftc.teamcode.subsystems.turret;

/**
 * Kalman filter that fuses odometry (motion) with the vision pose (position), decision 0003.
 *
 * It estimates the CORRECTION between odometry and the field: fused = odometry + bias.
 * Odometry moves the robot every loop; driving makes the bias less certain (odometry drift).
 * Each vision pose measures the bias as vision - odometry AT THE FRAME'S CAPTURE TIME, so the
 * camera's delay doesn't matter. Vision is trusted far more than odometry (small R, growing Q).
 * X and Y share one variance (isotropic), which is enough for a 2D position correction.
 *
 * A measurement far outside the expected error is held back (one bad frame can't jump the
 * pose); if several in a row agree with each other, the filter re-seeds to them (odometry
 * really did drift, or started in the wrong place).
 */
public final class PoseFusionFilter {

    /** Tunables, copied in by the caller each loop so FTC Dashboard edits apply live. */
    public static final class Params {
        /** Vision position error (1 sigma, inches) when its tags agree with each other. */
        public double visionSigmaIn = 3.0;
        /** Odometry drift per inch driven (1 sigma, inches per inch). */
        public double odoDriftPerIn = 0.05;
        /** Odometry drift with time alone (1 sigma, inches per second). */
        public double odoDriftInPerSec = 0.2;
        /** Reject a measurement more than this many sigmas from the current estimate. */
        public double gateSigma = 4.0;
        /** Re-seed after this many rejected frames in a row that agree with each other. */
        public int reseedFrames = 10;
        /** Rejected frames "agree" if within this distance of the previous rejected one. */
        public double reseedAgreeIn = 6.0;
        /** Skip vision while turning faster than this (deg/s): timing errors grow. */
        public double maxTurnRateDegPerSec = 150.0;
    }

    private static final double MAX_SIGMA_IN = 100.0;

    private boolean seeded;
    private double biasX, biasY;
    private double variance = MAX_SIGMA_IN * MAX_SIGMA_IN;
    private double lastOdoX = Double.NaN, lastOdoY = Double.NaN, lastMs = Double.NaN;
    private int accepted, rejected, reseeds, rejectRun;
    private double lastRejectX = Double.NaN, lastRejectY = Double.NaN;
    private double lastInnovationIn = Double.NaN;
    private boolean lastAccepted;

    /** Every loop: grow the uncertainty with distance driven and time. */
    public void predict(double odoX, double odoY, double nowMs, Params p) {
        lastAccepted = false;
        if (!Double.isFinite(odoX) || !Double.isFinite(odoY)) return;
        if (Double.isFinite(lastOdoX)) {
            double driven = Math.hypot(odoX - lastOdoX, odoY - lastOdoY);
            double dtS = Math.max(0, (nowMs - lastMs) / 1000.0);
            // Odometry drift is mostly systematic (scale, slip), so its sigma grows LINEARLY
            // with distance and time, not with the square root a random walk would give.
            double sigma = Math.sqrt(variance) + p.odoDriftPerIn * driven + p.odoDriftInPerSec * dtS;
            sigma = Math.min(sigma, MAX_SIGMA_IN);
            variance = sigma * sigma;
        }
        lastOdoX = odoX;
        lastOdoY = odoY;
        lastMs = nowMs;
    }

    /**
     * One vision pose. {@code odoAtCaptureX/Y} is odometry when the frame was taken.
     * {@code tagSpreadIn} (largest tag disagreement) inflates the measurement error.
     * Returns true if it was used.
     */
    public boolean update(double visionX, double visionY, double odoAtCaptureX, double odoAtCaptureY,
                          double tagSpreadIn, double headingRateDegPerSec, Params p) {
        if (!Double.isFinite(visionX) || !Double.isFinite(visionY)
                || !Double.isFinite(odoAtCaptureX) || !Double.isFinite(odoAtCaptureY)) return false;
        if (Math.abs(headingRateDegPerSec) > p.maxTurnRateDegPerSec) return false;
        double zx = visionX - odoAtCaptureX;
        double zy = visionY - odoAtCaptureY;
        double spread = Double.isFinite(tagSpreadIn) ? tagSpreadIn : 0;
        double r = p.visionSigmaIn * p.visionSigmaIn + 0.25 * spread * spread;

        if (!seeded) {
            seed(zx, zy, r);
            return true;
        }
        double ix = zx - biasX, iy = zy - biasY;
        double innovation = Math.hypot(ix, iy);
        lastInnovationIn = innovation;
        double s = variance + r;
        if (innovation * innovation > p.gateSigma * p.gateSigma * s) {
            rejected++;
            boolean agrees = rejectRun > 0
                    && Math.hypot(zx - lastRejectX, zy - lastRejectY) <= p.reseedAgreeIn;
            rejectRun = agrees ? rejectRun + 1 : 1;
            lastRejectX = zx;
            lastRejectY = zy;
            if (rejectRun >= p.reseedFrames) {
                reseeds++;
                seed(zx, zy, r);
                return true;
            }
            return false;
        }
        double k = variance / s;
        biasX += k * ix;
        biasY += k * iy;
        variance = (1 - k) * variance;
        accepted++;
        rejectRun = 0;
        lastAccepted = true;
        return true;
    }

    private void seed(double zx, double zy, double r) {
        biasX = zx;
        biasY = zy;
        variance = r;
        seeded = true;
        rejectRun = 0;
        lastAccepted = true;
        accepted++;
    }

    public void reset() {
        seeded = false;
        biasX = biasY = 0;
        variance = MAX_SIGMA_IN * MAX_SIGMA_IN;
        lastOdoX = lastOdoY = lastMs = Double.NaN;
        rejectRun = 0;
    }

    public boolean isSeeded() { return seeded; }
    /** Fused position = odometry + correction (NaN before the first vision pose). */
    public double fusedX(double odoX) { return seeded ? odoX + biasX : Double.NaN; }
    public double fusedY(double odoY) { return seeded ? odoY + biasY : Double.NaN; }
    public double getBiasX() { return biasX; }
    public double getBiasY() { return biasY; }
    public double getSigmaIn() { return Math.sqrt(variance); }
    public double getLastInnovationIn() { return lastInnovationIn; }
    public boolean wasAcceptedThisLoop() { return lastAccepted; }
    public int getAccepted() { return accepted; }
    public int getRejected() { return rejected; }
    public int getReseeds() { return reseeds; }
}
