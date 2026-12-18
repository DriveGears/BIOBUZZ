package org.firstinspires.ftc.teamcode.subsystems;

/**
 * One FlightRecorder column, declared once as a constant in the subsystem that owns it
 * (docs/claude/LOG_SCHEMA.md). The declaration is the column's documentation:
 * tools/logs/log_columns.py reads these to build the schema page and check names, and
 * lint rule R-022 asks new code to log through a Column instead of a string key.
 *
 * <pre>
 * static final Column RPM   = Column.num("shoot_rpm", "rpm", "measured flywheel speed");
 * static final Column READY = Column.bool("shoot_ready", "at speed and allowed to feed");
 * public void logTo(FlightRecorder rec) { RPM.put(rec, actualRpm); READY.put(rec, isAtSpeed()); }
 * </pre>
 *
 * Never throws (logging must never crash the robot): a bad name is caught by the tool, not here.
 */
public final class Column {
    public final String key;
    public final String unit;
    public final String description;
    public final boolean isBoolean;

    private Column(String key, String unit, String description, boolean isBoolean) {
        this.key = key;
        this.unit = unit;
        this.description = description;
        this.isBoolean = isBoolean;
    }

    /** A number. key = prefix_name_unit in snake_case, e.g. "shoot_rpm", "tur_error_deg". */
    public static Column num(String key, String unit, String description) {
        return new Column(key, unit, description, false);
    }

    /** A true/false value, logged as a boolean. */
    public static Column bool(String key, String description) {
        return new Column(key, "", description, true);
    }

    public void put(FlightRecorder rec, double value) {
        if (rec != null) rec.put(key, value);
    }

    public void put(FlightRecorder rec, boolean value) {
        if (rec != null) rec.put(key, value);
    }

    @Override
    public String toString() {
        return key;
    }
}
