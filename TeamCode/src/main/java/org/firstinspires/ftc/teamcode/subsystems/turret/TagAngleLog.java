package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.qualcomm.hardware.limelightvision.LLResultTypes;

import org.firstinspires.ftc.teamcode.subsystems.FlightRecorder;

import java.util.List;

/**
 * Logging only: each visible tag's angles from the camera, for building and checking
 * {@link HiveTagMap} and angle-based localization offline (docs/decisions/0003). Uses
 * tx/ty, which do not need Limelight Full 3D or the marker size. Angles are corrected for
 * the camera mounting like the rest of the turret code ({@link TagGeometry}).
 * Filled only on loops with a new Limelight frame, so each frame appears once in the log;
 * other loops log id -1 / NaN. Pair with vis_ticks_at_capture and odo_* in the same row.
 */
public final class TagAngleLog {
    public static final int SLOTS = 4;

    private final String[] idKeys = new String[SLOTS];
    private final String[] txKeys = new String[SLOTS];
    private final String[] tyKeys = new String[SLOTS];
    private final String[] areaKeys = new String[SLOTS];
    private final int[] ids = new int[SLOTS];
    private final double[] txDeg = new double[SLOTS];
    private final double[] tyDeg = new double[SLOTS];
    private final double[] area = new double[SLOTS];
    private int count;
    private int seen;

    public TagAngleLog() {
        for (int i = 0; i < SLOTS; i++) {
            idKeys[i] = "vis_tag" + i + "_id";
            txKeys[i] = "vis_tag" + i + "_tx_deg";
            tyKeys[i] = "vis_tag" + i + "_ty_deg";
            areaKeys[i] = "vis_tag" + i + "_area";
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
            ids[count] = tag.getFiducialId();
            txDeg[count] = TagGeometry.correctedTargetXDegrees(tag);
            tyDeg[count] = TagGeometry.correctedTargetYDegrees(tag);
            area[count] = tag.getTargetArea();
            count++;
        }
    }

    public void logTo(FlightRecorder r) {
        r.put("vis_tag_seen", seen);
        for (int i = 0; i < SLOTS; i++) {
            boolean has = i < count;
            r.put(idKeys[i], has ? ids[i] : -1);
            r.put(txKeys[i], has ? txDeg[i] : Double.NaN);
            r.put(tyKeys[i], has ? tyDeg[i] : Double.NaN);
            r.put(areaKeys[i], has ? area[i] : Double.NaN);
        }
    }
}
