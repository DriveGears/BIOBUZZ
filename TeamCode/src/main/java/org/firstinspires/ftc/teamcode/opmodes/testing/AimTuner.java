package org.firstinspires.ftc.teamcode.opmodes.testing;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.OdometryConfig;
import org.firstinspires.ftc.teamcode.subsystems.FlightRecorder;
import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;

/**
 * Live aim-calibration menu shared by the test OpModes (turretTest, ShooterRpmTester).
 * Each OpMode maps its own buttons to next/previous/increase/decrease/reset.
 * Every value is restored on restore(), so a test can never leak into competition;
 * the final values are written to the log events so they can be copied into source.
 */
final class AimTuner {

    /** Official cluster dimensions are intentionally excluded; these are robot calibrations. */
    enum Setting {
        FINAL_AIM_OFFSET_DEG("AIM_OFFSET_DEG", "deg", 0.10,
                "Final left/right trim applied to every shot"),
        LAUNCH_ANGLE_FUDGE_FACTOR("LAUNCH_ANGLE_FUDGE_FACTOR", "x", 0.005,
                "Raise if corner shots land inside (turned left -> hits right)"),
        CAMERA_HEIGHT_IN("CAMERA_HEIGHT_IN", "in", 0.10,
                "Measured Limelight lens height from the floor"),
        CAMERA_UP_ANGLE_DEG("CAMERA_UP_ANGLE_DEG", "deg", 0.10,
                "Measured Limelight upward mounting pitch"),
        DEFAULT_TAG_HEIGHT_IN("DEFAULT_TAG_HEIGHT_IN", "in", 0.10,
                "Measured AprilTag center height from the floor"),
        TURRET_PIVOT_FORWARD_IN("TURRET_PIVOT_FORWARD_IN", "in", 0.10,
                "Turret pivot position forward of the odometry origin"),
        TURRET_PIVOT_LEFT_IN("TURRET_PIVOT_LEFT_IN", "in", 0.10,
                "Turret pivot position left of the odometry origin");

        final String label;
        final String unit;
        final double step;
        final String help;

        Setting(String label, String unit, double step, String help) {
            this.label = label;
            this.unit = unit;
            this.step = step;
            this.help = help;
        }
    }

    private final turretSubsystem turret;
    private final FlightRecorder rec;
    private final double[] startValues;
    private Setting selected = Setting.FINAL_AIM_OFFSET_DEG;

    /** Snapshots every value as the "start" to reset and restore to. */
    AimTuner(turretSubsystem turret, FlightRecorder rec) {
        this.turret = turret;
        this.rec = rec;
        startValues = new double[Setting.values().length];
        for (Setting s : Setting.values()) startValues[s.ordinal()] = get(s);
    }

    void next() {
        Setting[] all = Setting.values();
        selected = all[(selected.ordinal() + 1) % all.length];
    }

    void previous() {
        Setting[] all = Setting.values();
        selected = all[(selected.ordinal() + all.length - 1) % all.length];
    }

    void increase() {
        set(selected, get(selected) + selected.step);
        rec.event("CALIBRATION_INCREASE name=" + selected.label + " value=" + get(selected));
    }

    void decrease() {
        set(selected, get(selected) - selected.step);
        rec.event("CALIBRATION_DECREASE name=" + selected.label + " value=" + get(selected));
    }

    void reset() {
        set(selected, startValues[selected.ordinal()]);
        rec.event("CALIBRATION_RESET name=" + selected.label + " value=" + get(selected));
    }

    /** Logs the final values, then puts every value back to where the OpMode started. */
    void restore() {
        StringBuilder summary = new StringBuilder("--- CALIBRATION RESULTS (copy into source) ---\n");
        for (Setting s : Setting.values()) {
            summary.append(s.label).append('=')
                    .append(String.format(java.util.Locale.US, "%.4f", get(s)))
                    .append(' ').append(s.unit).append('\n');
        }
        rec.event(summary.toString());
        for (Setting s : Setting.values()) set(s, startValues[s.ordinal()]);
    }

    void logTo(FlightRecorder r) {
        r.put("tune_calibration_index", selected.ordinal());
        r.put("tune_calibration_value", get(selected));
        r.put("tune_calibration_start_value", startValues[selected.ordinal()]);
    }

    void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Selected Calibration", "%d/%d %s",
                selected.ordinal() + 1, Setting.values().length, selected.label);
        telemetry.addData("Meaning", selected.help);
        telemetry.addData("Live / Start / Step", "%+.3f / %+.3f / %.3f %s",
                get(selected), startValues[selected.ordinal()], selected.step, selected.unit);
        telemetry.addData("Save After Test", "copy %s = %+.3f", selected.label, get(selected));
    }

    private double get(Setting s) {
        switch (s) {
            case FINAL_AIM_OFFSET_DEG: return turret.getTotalAimOffsetDeg();
            case LAUNCH_ANGLE_FUDGE_FACTOR: return turretSubsystem.LAUNCH_ANGLE_FUDGE_FACTOR;
            case CAMERA_HEIGHT_IN: return VisionSubsystem.CAMERA_HEIGHT_IN;
            case CAMERA_UP_ANGLE_DEG: return VisionSubsystem.CAMERA_UP_ANGLE_DEG;
            case DEFAULT_TAG_HEIGHT_IN: return VisionSubsystem.DEFAULT_TAG_HEIGHT_IN;
            case TURRET_PIVOT_FORWARD_IN: return OdometryConfig.TURRET_PIVOT_FORWARD_IN;
            case TURRET_PIVOT_LEFT_IN: return OdometryConfig.TURRET_PIVOT_LEFT_IN;
            default: throw new IllegalArgumentException("Unknown calibration " + s);
        }
    }

    private void set(Setting s, double value) {
        switch (s) {
            case FINAL_AIM_OFFSET_DEG:
                turret.setRuntimeAimTrimDeg(clamp(value - turretSubsystem.AIM_OFFSET_DEG, -15, 15));
                break;
            case LAUNCH_ANGLE_FUDGE_FACTOR:
                turretSubsystem.LAUNCH_ANGLE_FUDGE_FACTOR = clamp(value, -0.50, 0.50);
                break;
            case CAMERA_HEIGHT_IN:
                VisionSubsystem.CAMERA_HEIGHT_IN = clamp(value, 1, 40);
                break;
            case CAMERA_UP_ANGLE_DEG:
                VisionSubsystem.CAMERA_UP_ANGLE_DEG = clamp(value, -20, 80);
                break;
            case DEFAULT_TAG_HEIGHT_IN:
                VisionSubsystem.DEFAULT_TAG_HEIGHT_IN = clamp(value, 1, 100);
                break;
            case TURRET_PIVOT_FORWARD_IN:
                OdometryConfig.TURRET_PIVOT_FORWARD_IN = clamp(value, -24, 24);
                break;
            case TURRET_PIVOT_LEFT_IN:
                OdometryConfig.TURRET_PIVOT_LEFT_IN = clamp(value, -24, 24);
                break;
            default:
                throw new IllegalArgumentException("Unknown calibration " + s);
        }
        turret.refreshAimCalibration();
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
