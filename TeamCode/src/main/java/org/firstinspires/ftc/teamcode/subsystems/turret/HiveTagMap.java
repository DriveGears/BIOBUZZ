package org.firstinspires.ftc.teamcode.subsystems.turret;

/**
 * Where every HIVE AprilTag (IDs 30-45) is on the field, from the competition manual
 * (TU13, sections 9.6 and 9.9). Pure geometry, no hardware, not used by any OpMode yet:
 * it is the tag map for our own vision localization (docs/decisions/0003).
 *
 * Frame: Pedro's field frame, the same one odometry uses. Origin = corner where the audience
 * wall meets the red wall, +X toward the blue wall, +Y toward the far wall, +Z up from the
 * TILES. Inches. The HIVE structure is centred at (72, 72).
 *
 * The tags are on the underside of each CELL, and each HIVE tips 30 degrees about a pivot
 * axis parallel to X, so every tag has two poses: its CELL raised or lowered.
 *
 * LAYOUT = OUR PRACTICE FIELD, not manual Fig 9-17: there each HIVE stands turned 180 degrees.
 * Near the start wall (y < 72): red 30-33 and blue 42-45, IDs increasing in +X. Far wall
 * (y > 72): red 34-37 and blue 38-41, IDs increasing in -X. Checked 2026-12-17 in
 * 20261217_150201_teleop (red 30-33 near CELL: camera range vs odometry +5 in over 378 frames;
 * tag 33 right of 30 in 526/526 frames) and by Emil (42-45 on the near blue CELL). The far
 * CELLS' order follows from the 180 degree turn and is not yet checked. Re-check on a
 * competition field.
 */
public final class HiveTagMap {
    private HiveTagMap() { }

    /** Which CELL of one HIVE is raised. NEAR = the CELL on the y < 72 side, FAR = y > 72. */
    public enum HiveState { NEAR_UP, FAR_UP }

    /** Field centre in Pedro's frame (144 in field); the HIVE structure sits here (manual 9.6). */
    public static final double FIELD_CENTER_IN = 72.0;
    /** Pivot axis height above the TILES (manual 9.6.1). */
    public static final double PIVOT_HEIGHT_IN = 43.95;
    /** Red HIVE centre to blue HIVE centre, along X (manual Fig 9-10). */
    public static final double HIVE_CENTER_SPACING_IN = 25.5;
    /** One HIVE, outer end of one CELL to outer end of the other, along Y (Fig 9-9). */
    public static final double HIVE_LENGTH_IN = 42.91;
    /** How far a HIVE tips from level in either stable position (Fig 9-10). */
    public static final double TILT_DEG = 30.0;
    /** Front (outer end) of a CELL to the cluster's reference-hole line (Fig 9-15). */
    public static final double CELL_FRONT_TO_HOLES_IN = 9.938;
    /** Reference-hole line to the cluster centre line; the tags are on the front side (Fig 9-15). */
    public static final double HOLES_TO_CLUSTER_CENTER_IN = 2.75;
    /** Tag centres from the cluster centre, in the order shown in Fig 9-15. */
    public static final double[] TAG_OFFSETS_IN = {-6.5, -2.75, 2.75, 6.5};
    /** "Bottom of HIVE above TILES" with the HIVE tipped (Fig 9-10). */
    public static final double LOWEST_POINT_HEIGHT_IN = 30.6;

    private static final double TILT_RAD = Math.toRadians(TILT_DEG);
    private static final double HALF_LENGTH_IN = HIVE_LENGTH_IN / 2.0;

    /**
     * ESTIMATE, check against a robot run: how far the tag face sits below the pivot axis with
     * the HIVE level (about 3.0 in). Derived by assuming the manual's lowest point is the
     * lowered CELL's outer bottom edge, in the same plane as the tags.
     */
    public static final double CLUSTER_BELOW_PIVOT_IN =
            ((PIVOT_HEIGHT_IN - LOWEST_POINT_HEIGHT_IN) - HALF_LENGTH_IN * Math.sin(TILT_RAD))
                    / Math.cos(TILT_RAD);

    /** Cluster centre distance from the pivot along the HIVE, with the HIVE level (about 14.3 in). */
    public static final double CLUSTER_FROM_PIVOT_IN =
            HALF_LENGTH_IN - (CELL_FRONT_TO_HOLES_IN - HOLES_TO_CLUSTER_CENTER_IN);

    /** One tag's field pose. All vectors are unit length except position. */
    public static final class TagPose {
        public final int id;
        /** Tag centre {x, y, z}, inches. */
        public final double[] position;
        /** Direction the printed face points (out of the tag, toward the camera). */
        public final double[] normal;
        /** Direction of the tag's top edge (its bottom edge faces the field centre). */
        public final double[] up;

        TagPose(int id, double[] position, double[] normal, double[] up) {
            this.id = id;
            this.position = position;
            this.normal = normal;
            this.up = up;
        }
    }

    public static boolean isHiveTag(int id) {
        return id >= 30 && id <= 45;
    }

    /** Red CELLS carry 30-37, blue CELLS 38-45 (manual 9.9). */
    public static boolean isRedTag(int id) {
        return id >= 30 && id <= 37;
    }

    /** Our practice field: the y > 72 CELLS carry 34-37 (red) and 38-41 (blue). */
    public static boolean isFarCellTag(int id) {
        return id >= 34 && id <= 41;
    }

    /** The tag's pose with its HIVE in {@code state}, or null if {@code id} is not a HIVE tag. */
    public static TagPose tagPose(int id, HiveState state) {
        if (!isHiveTag(id)) return null;
        int index = (id - 30) % 4;
        boolean far = isFarCellTag(id);
        double hiveX = FIELD_CENTER_IN + (isRedTag(id) ? -1 : 1) * HIVE_CENTER_SPACING_IN / 2.0;
        double side = far ? 1 : -1;

        // Practice field: near CELLS run 30->33 / 42->45 in +X, far CELLS run in -X
        // (each HIVE turned 180 degrees from manual Fig 9-17).
        double x = hiveX + (far ? -1 : 1) * TAG_OFFSETS_IN[index];

        // Level HIVE, relative to the pivot: then tip it about the X axis.
        double angle = state == HiveState.FAR_UP ? TILT_RAD : -TILT_RAD;
        double[] yz = rotate(side * CLUSTER_FROM_PIVOT_IN, -CLUSTER_BELOW_PIVOT_IN, angle);
        double[] normalYz = rotate(0, -1, angle);
        double[] upYz = rotate(side, 0, angle);

        return new TagPose(id,
                new double[] {x, FIELD_CENTER_IN + yz[0], PIVOT_HEIGHT_IN + yz[1]},
                new double[] {0, normalYz[0], normalYz[1]},
                new double[] {0, upYz[0], upYz[1]});
    }

    /** Rotates (y, z) about the X axis; a positive angle raises +Y. */
    static double[] rotate(double y, double z, double angleRad) {
        double c = Math.cos(angleRad);
        double s = Math.sin(angleRad);
        return new double[] {y * c - z * s, y * s + z * c};
    }
}
