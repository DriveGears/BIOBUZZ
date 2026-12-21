package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class BuildInfoTest {
    @Test
    public void summaryNamesBranchAndCommit() {
        assertFalse(BuildInfo.COMMIT.isEmpty());
        assertTrue(BuildInfo.summary().contains("@" + BuildInfo.COMMIT));
    }
}
