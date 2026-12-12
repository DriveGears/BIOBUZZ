package org.firstinspires.ftc.teamcode.opmodes.competitionAutoOp.ThreeTip;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem;

@Autonomous(name = "Red Auto (Upward Cell - 3 Tips)", group = "Competition")
public class ThreeRedAuto extends ThreeTipAuto {
    @Override
    protected turretSubsystem.Alliance competitionAlliance() {
        return turretSubsystem.Alliance.RED;
    }
}
