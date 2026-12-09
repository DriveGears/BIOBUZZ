package org.firstinspires.ftc.teamcode.opmodes.competitionAutoOp.TwoTip;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem;

@Autonomous(name = "Blue Auto (Upward Cell - 2 Tips)", group = "Competition")
public class TwoBlueAuto extends TwoTipAuto {
    @Override
    protected turretSubsystem.Alliance competitionAlliance() {
        return turretSubsystem.Alliance.BLUE;
    }
}
