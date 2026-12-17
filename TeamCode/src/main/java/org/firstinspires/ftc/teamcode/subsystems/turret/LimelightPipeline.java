package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem;

/** Starts the Limelight on the AprilTag pipeline and confirms the camera really switched. */
public final class LimelightPipeline {
    private final Limelight3A limelight;
    private final TurretEvents events;
    private final boolean switchAccepted;
    private int reportedPipeline = -1;
    private boolean ready;

    public LimelightPipeline(Limelight3A limelight, TurretEvents events) {
        this.limelight = limelight;
        this.events = events;
        switchAccepted = limelight.pipelineSwitch(turretSubsystem.APRILTAG_PIPELINE);
        limelight.setPollRateHz(100);
        limelight.start();
    }

    /** Polls the camera until the startup pipeline is confirmed. */
    public void refresh() {
        if (ready) return;
        check(limelight.getLatestResult());
    }

    public void check(LLResult result) {
        if (ready) return;
        reportedPipeline = result == null ? -1 : result.getPipelineIndex();
        ready = result != null
                && result.getStaleness() >= 0
                && result.getStaleness() < turretSubsystem.MAX_RESULT_AGE_MS
                && reportedPipeline == turretSubsystem.APRILTAG_PIPELINE;
        if (ready) {
            events.event("LIMELIGHT_PIPELINE_CONFIRMED pipeline=" + reportedPipeline
                    + " switchAccepted=" + switchAccepted);
        }
    }

    public String getStatus() {
        int expected = turretSubsystem.APRILTAG_PIPELINE;
        if (ready) return "OK: pipeline " + expected + " (startup confirmed)";
        return "WAITING: expected " + expected
                + ", reported " + (reportedPipeline < 0 ? "unknown"
                        : String.valueOf(reportedPipeline))
                + "; switch " + (switchAccepted ? "accepted; awaiting fresh frame"
                        : "FAILED; re-INIT to retry");
    }

    public boolean isReady() { return ready; }
    public int getReportedPipeline() { return reportedPipeline; }
    public boolean wasSwitchAccepted() { return switchAccepted; }

    public void stop() {
        limelight.stop();
    }
}
