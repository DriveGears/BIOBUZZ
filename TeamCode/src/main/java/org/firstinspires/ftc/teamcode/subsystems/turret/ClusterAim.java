package org.firstinspires.ftc.teamcode.subsystems.turret;

/** Result of aiming at one cluster: horizontal angle to its opening, average ty, floor range. */
public final class ClusterAim {
    public final double txDeg;
    public final double averageTyDeg;
    public final double horizontalDistanceIn;

    public ClusterAim(double txDeg, double averageTyDeg, double horizontalDistanceIn) {
        this.txDeg = txDeg;
        this.averageTyDeg = averageTyDeg;
        this.horizontalDistanceIn = horizontalDistanceIn;
    }
}
