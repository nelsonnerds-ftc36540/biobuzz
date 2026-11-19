package org.firstinspires.ftc.teamcode;

public class RelativePose {
    public final double forwardInches;
    public final double strafeInches;
    public final double turnDegrees;

    public RelativePose(double strafeInches, double forwardInches, double turnDegrees) {
        this.forwardInches = forwardInches;
        this.strafeInches = strafeInches;
        this.turnDegrees = turnDegrees;
    }
}
