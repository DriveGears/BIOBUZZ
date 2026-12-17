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
 */
public final class HiveTagMap {
    private HiveTagMap() { }

    /** Which CELL of one HIVE is raised. FAR = the CELL on the side opposite the audience. */
    public enum HiveState { FAR_UP, AUDIENCE_UP }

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

    /** CELLS opposite the audience carry 30-33 (red) and 42-45 (blue). */
    public static boolean isFarCellTag(int id) {
        return (id >= 30 && id <= 33) || (id >= 42 && id <= 45);
    }

    /** The tag's pose with its HIVE in {@code state}, or null if {@code id} is not a HIVE tag. */
    public static TagPose tagPose(int id, HiveState state) {
        if (!isHiveTag(id)) return null;
        int index = (id - 30) % 4;
        boolean far = isFarCellTag(id);
        double hiveX = FIELD_CENTER_IN + (isRedTag(id) ? -1 : 1) * HIVE_CENTER_SPACING_IN / 2.0;
        double side = far ? 1 : -1;

        // Fig 9-17 (top view): far CELLS read 33 32 31 30 / 45 44 43 42 left to right,
        // audience CELLS read 34 35 36 37 / 38 39 40 41, so ID order runs opposite in X.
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
