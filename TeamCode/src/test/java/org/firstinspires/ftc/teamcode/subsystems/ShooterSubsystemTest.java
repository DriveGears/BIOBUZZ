package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;
import org.objenesis.ObjenesisStd;

/**
 * Checks the shooter's distance -> RPM table and limits without a robot.
 * Run: ./gradlew :TeamCode:testDebugUnitTest
 */
public class ShooterSubsystemTest {

    /** rpmForDistance() only reads the static table, so no hardware is needed. */
    private static shooterSubsystem shooterWithoutHardware() {
        return new ObjenesisStd().newInstance(shooterSubsystem.class);
    }

    @Test
    public void tableHasMatchingLengths() {
        assertTrue("SHOT_DISTANCE_IN must not be empty", shooterSubsystem.SHOT_DISTANCE_IN.length > 0);
        assertEquals("SHOT_DISTANCE_IN and SHOT_RPM must have the same number of entries",
                shooterSubsystem.SHOT_DISTANCE_IN.length, shooterSubsystem.SHOT_RPM.length);
    }

    @Test
    public void tableDistancesStrictlyIncrease() {
        double[] d = shooterSubsystem.SHOT_DISTANCE_IN;
        for (int i = 1; i < d.length; i++) {
            assertTrue("SHOT_DISTANCE_IN must increase: entry " + i + " (" + d[i] + ") <= entry "
                    + (i - 1) + " (" + d[i - 1] + ")", d[i] > d[i - 1]);
        }
    }

    @Test
    public void tableRpmsAreWithinMotorLimits() {
        for (double rpm : shooterSubsystem.SHOT_RPM) {
            assertTrue("SHOT_RPM " + rpm + " must be between 0 and MAX_RPM " + shooterSubsystem.MAX_RPM,
                    rpm > 0 && rpm <= shooterSubsystem.MAX_RPM);
        }
        assertTrue("COMPETITION_RPM must be between 0 and MAX_RPM",
                shooterSubsystem.COMPETITION_RPM > 0
                        && shooterSubsystem.COMPETITION_RPM <= shooterSubsystem.MAX_RPM);
    }

    @Test
    public void defaultGainsAreNonNegative() {
        assertTrue(shooterSubsystem.DEFAULT_KP >= 0);
        assertTrue(shooterSubsystem.DEFAULT_KI >= 0);
        assertTrue(shooterSubsystem.DEFAULT_KD >= 0);
        assertTrue(shooterSubsystem.DEFAULT_KF >= 0);
    }

    @Test
    public void rpmHoldsEndpointsOutsideTable() {
        shooterSubsystem s = shooterWithoutHardware();
        double[] d = shooterSubsystem.SHOT_DISTANCE_IN;
        double[] r = shooterSubsystem.SHOT_RPM;
        assertEquals(r[0], s.rpmForDistance(d[0] - 50), 1e-9);
        assertEquals(r[r.length - 1], s.rpmForDistance(d[d.length - 1] + 50), 1e-9);
    }

    @Test
    public void rpmMatchesEachCalibrationPoint() {
        shooterSubsystem s = shooterWithoutHardware();
        for (int i = 0; i < shooterSubsystem.SHOT_DISTANCE_IN.length; i++) {
            assertEquals(shooterSubsystem.SHOT_RPM[i],
                    s.rpmForDistance(shooterSubsystem.SHOT_DISTANCE_IN[i]), 1e-9);
        }
    }

    @Test
    public void rpmInterpolatesBetweenPoints() {
        shooterSubsystem s = shooterWithoutHardware();
        double[] d = shooterSubsystem.SHOT_DISTANCE_IN;
        double[] r = shooterSubsystem.SHOT_RPM;
        for (int i = 0; i + 1 < d.length; i++) {
            double mid = (d[i] + d[i + 1]) / 2.0;
            assertEquals((r[i] + r[i + 1]) / 2.0, s.rpmForDistance(mid), 1e-9);
        }
    }
}
