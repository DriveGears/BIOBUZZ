package org.firstinspires.ftc.teamcode.opmodes.competitionAutoOp.TwoOneTip;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem;

@Autonomous(name = "Blue Auto (Upward Cell - 2+1 Tips)", group = "Competition")
public class TwoOneBlue extends TwoOneAuto {
    @Override
    protected turretSubsystem.Alliance competitionAlliance() {
        return turretSubsystem.Alliance.BLUE;
    }
}
