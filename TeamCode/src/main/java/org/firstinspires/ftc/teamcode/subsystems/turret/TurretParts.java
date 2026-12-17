package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.qualcomm.hardware.limelightvision.Limelight3A;

/** Every turret component, created once by turretSubsystem and shared with the parts that read them. */
public final class TurretParts {
    public Limelight3A limelight;
    public LimelightPipeline pipeline;
    public EncoderHistory encoderHistory;
    public TurretIndicator indicator;
    public AimCalibration aimCalibration;
    public OdometryTracker odometry;
    public MotionDetector motion;
    public DistanceFilter distance;
    public BankAim bankAim;
    public ClusterAimCalculator aimCalculator;
    public FieldTargetFusion fusion;
    public LandmarkTracker landmarks;
    public ClusterSelector selector;
    public VisionTracker vision;
    public TurretMotorControl motor;
    public TrackingStateMachine tracking;
    public AimReadiness readiness;
}
