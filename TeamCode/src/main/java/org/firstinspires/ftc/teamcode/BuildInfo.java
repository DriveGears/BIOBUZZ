package org.firstinspires.ftc.teamcode;

/**
 * Which code is running on the robot. Values are stamped in at build time from git
 * (TeamCode/build.gradle), so the Driver Station and every flight-recorder log can be
 * matched to an exact commit. "+local" means the build included uncommitted edits.
 */
public final class BuildInfo {
    public static final String COMMIT = BuildConfig.GIT_COMMIT;
    public static final String BRANCH = BuildConfig.GIT_BRANCH;
    public static final boolean DIRTY = BuildConfig.GIT_DIRTY;
    public static final String BUILD_TIME = BuildConfig.BUILD_TIME;

    private BuildInfo() {
    }

    /** Short form for the Driver Station, e.g. "master@0858b9d" or "kayla/2tip@1a2b3c4+local". */
    public static String summary() {
        return BRANCH + "@" + COMMIT + (DIRTY ? "+local" : "");
    }

    /** Adds build.* keys to a flight-recorder config snapshot. */
    public static void addTo(java.util.Map<String, String> config) {
        config.put("build.commit", COMMIT);
        config.put("build.branch", BRANCH);
        config.put("build.dirty", String.valueOf(DIRTY));
        config.put("build.time", BUILD_TIME);
    }
}
