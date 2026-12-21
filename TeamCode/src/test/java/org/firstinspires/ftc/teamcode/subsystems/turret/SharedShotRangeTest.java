package org.firstinspires.ftc.teamcode.subsystems.turret;

import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem;
import org.junit.Test;
import org.objenesis.ObjenesisStd;

import java.lang.reflect.Field;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

public class SharedShotRangeTest {
    private static turretSubsystem turret() throws Exception {
        turretSubsystem turret = new ObjenesisStd().newInstance(turretSubsystem.class);
        DistanceFilter distance = new DistanceFilter(message -> { });
        distance.update(40, true, 0);
        set(turret, "distance", distance);
        set(turret, "shooterRange", new OdometryShotRange());
        return turret;
    }

    private static void set(Object target, String name, Object value) throws Exception {
        Field field = turretSubsystem.class.getDeclaredField(name);
        field.setAccessible(true);
        field.set(target, value);
    }

    private static OdometryShotRange.Sample confirmed(turretSubsystem turret, boolean enabled) {
        OdometryShotRange.Sample sample = new OdometryShotRange.Sample();
        sample.cluster = 30;
        sample.rawPose = new double[]{0, 0, 0};
        sample.healthy = true;
        sample.odometryAgeMs = 0;
        sample.baselineIn = 40;
        for (int frame = 1; frame <= 60; frame++) {
            sample.nowMs = frame * 20;
            sample.observation = new OdometryShotRange.Observation(sample.nowMs - 10, 30, 80, 0);
            turret.getShotRangeTrial().update(sample, enabled);
        }
        return sample;
    }

    @Test public void defaultSharedEstimatorCannotChangeCompetitionRpmInput() throws Exception {
        turretSubsystem turret = turret();
        confirmed(turret, false);
        assertTrue(turret.getShotRangeTrial().isValid());
        assertEquals(80, turret.getShotRangeTrial().getRangeIn(), 1e-9);
        assertEquals(40, turret.getShooterDistanceIn(), 1e-9);
        assertTrue(turret.isShotRangeFeedAllowed());
    }

    @Test public void optInChangesOnlyItsOwnInstanceAndRollbackIsImmediate() throws Exception {
        turretSubsystem trial = turret();
        turretSubsystem normal = turret();
        trial.setOdometryRangeEnabled(true);
        confirmed(trial, true);
        assertEquals(80, trial.getShooterDistanceIn(), 1e-9);
        assertEquals(40, normal.getShooterDistanceIn(), 1e-9);
        assertTrue(trial.isShotRangeFeedAllowed());
        trial.setOdometryRangeEnabled(false);
        assertEquals(40, trial.getShooterDistanceIn(), 1e-9);
    }

    @Test public void invalidActiveRangeRequiresCallerToBlockForwardFeed() throws Exception {
        turretSubsystem turret = turret();
        turret.setOdometryRangeEnabled(true);
        OdometryShotRange.Sample sample = confirmed(turret, true);
        sample.nowMs += 20;
        sample.healthy = false;
        turret.getShotRangeTrial().update(sample, true);
        assertFalse(turret.isShotRangeFeedAllowed());
        turret.setOdometryRangeEnabled(false);
        assertTrue(turret.isShotRangeFeedAllowed());
    }
}
