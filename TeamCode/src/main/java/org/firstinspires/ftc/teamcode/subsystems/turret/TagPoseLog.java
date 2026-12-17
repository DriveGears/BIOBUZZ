package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.qualcomm.hardware.limelightvision.LLResultTypes;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.subsystems.FlightRecorder;

import java.util.List;

/**
 * Logging only: each visible tag's pose in camera space, for building and checking
 * {@link HiveTagMap} offline (docs/decisions/0003). Filled only on loops with a new
 * Limelight frame, so each frame appears once in the log; other loops log id -1 / NaN.
 * Pair with vis_ticks_at_capture and odo_* in the same row.
 */
public final class TagPoseLog {
    public static final int SLOTS = 4;
    private static final int FIELDS = 6;
    private static final String[] SUFFIXES =
            {"_x_in", "_y_in", "_z_in", "_yaw_deg", "_pitch_deg", "_roll_deg"};

    private final String[] idKeys = new String[SLOTS];
    private final String[][] valueKeys = new String[SLOTS][FIELDS];
    private final int[] ids = new int[SLOTS];
    private final double[][] values = new double[SLOTS][FIELDS];
    private int count;
    private int seen;

    public TagPoseLog() {
        for (int i = 0; i < SLOTS; i++) {
            idKeys[i] = "vis_tag" + i + "_id";
            for (int f = 0; f < FIELDS; f++) valueKeys[i][f] = "vis_tag" + i + SUFFIXES[f];
        }
    }

    /** Call at the start of every loop. */
    public void clear() {
        count = 0;
        seen = 0;
    }

    /** Call once per new frame with every tag the Limelight returned. */
    public void record(List<LLResultTypes.FiducialResult> tags) {
        clear();
        if (tags == null) return;
        seen = tags.size();
        for (LLResultTypes.FiducialResult tag : tags) {
            if (count >= SLOTS) break;
            Pose3D pose = tag.getTargetPoseCameraSpace();
            if (pose == null || pose.getPosition() == null || pose.getOrientation() == null) continue;
            Position pos = pose.getPosition();
            YawPitchRollAngles ypr = pose.getOrientation();
            double[] v = values[count];
            v[0] = DistanceUnit.INCH.fromUnit(pos.unit, pos.x);
            v[1] = DistanceUnit.INCH.fromUnit(pos.unit, pos.y);
            v[2] = DistanceUnit.INCH.fromUnit(pos.unit, pos.z);
            v[3] = ypr.getYaw(AngleUnit.DEGREES);
            v[4] = ypr.getPitch(AngleUnit.DEGREES);
            v[5] = ypr.getRoll(AngleUnit.DEGREES);
            ids[count] = tag.getFiducialId();
            count++;
        }
    }

    public void logTo(FlightRecorder r) {
        r.put("vis_tag_seen", seen);
        for (int i = 0; i < SLOTS; i++) {
            boolean has = i < count;
            r.put(idKeys[i], has ? ids[i] : -1);
            for (int f = 0; f < FIELDS; f++) r.put(valueKeys[i][f], has ? values[i][f] : Double.NaN);
        }
    }
}
