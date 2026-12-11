package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

public final class OpModeStorage {
    private static Pose autonomousEndPose;

    private OpModeStorage() {}

    public static synchronized void saveAutonomousEndPose(Pose pose) {
        if (pose == null
                || !Double.isFinite(pose.x())
                || !Double.isFinite(pose.y())
                || !Double.isFinite(pose.heading())) {
            autonomousEndPose = null;
            return;
        }

        autonomousEndPose = new Pose(pose.x(), pose.y(), pose.heading());
    }

    // Read once so a later TeleOp doesn't start from an old autonomous pose.
    public static synchronized Pose takeAutonomousEndPose() {
        Pose saved = autonomousEndPose;
        autonomousEndPose = null;
        return saved;
    }

    public static synchronized void clearAutonomousEndPose() {
        autonomousEndPose = null;
    }
}