package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.Arrays;
import java.util.Map;

import org.junit.Test;
import org.objenesis.ObjenesisStd;

public class ShooterConfigSnapshotTest {

    @Test
    public void configurationRecordsShotTableAlongsideControllerSettings() {
        shooterSubsystem shooter = new ObjenesisStd().newInstance(shooterSubsystem.class);
        Map<String, String> snapshot = shooter.configSnapshot();

        assertEquals(Arrays.toString(shooterSubsystem.SHOT_DISTANCE_IN),
                snapshot.get("shooter.shot_distance_in"));
        assertEquals(Arrays.toString(shooterSubsystem.SHOT_RPM),
                snapshot.get("shooter.shot_rpm"));
        assertTrue(snapshot.containsKey("shooter.kp"));
        assertTrue(snapshot.containsKey("shooter.ready_stable_seconds"));
    }
}
