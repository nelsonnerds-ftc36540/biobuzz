package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.robotcore.external.Const;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.Constants.Quadrant;
import org.firstinspires.ftc.teamcode.Constants.Alliance;
import org.firstinspires.ftc.teamcode.Constants.Station;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Arrays;

public class Driver extends Subsystem {
    private final Follower follower;
    private double headingOffset = 0;
    public double speedScale;
    public double maxSpeed = 1;

    public Alliance alliance;
    public static Pose blueScoringShoot = new Pose(88, 130, Math.toRadians(90));
    public static Pose blueAudienceShoot = new Pose(82, 9.625, Math.toRadians(270));
    public static Pose redScoringShoot = new Pose(62, 130, Math.toRadians(90));
    public static Pose redAudienceShoot = new Pose(56, 9.625, Math.toRadians(270));
    Map<Quadrant, Pose> ShootPose = Map.of(
        Quadrant.BLUE_SCORING, blueScoringShoot,
        Quadrant.BLUE_AUDIENCE, blueAudienceShoot,
        Quadrant.RED_SCORING, redScoringShoot,
        Quadrant.RED_AUDIENCE, redAudienceShoot
    );

    public Driver(RobotContext ctx) {
        super(ctx);
        this.follower = Constants.create(hardwareMap);
    }

    public Pose relativePose(Pose currentPose, RelativePose targetRelativePose) {
        double startHeading = currentPose.heading();
        double targetHeading = startHeading + Math.toRadians(targetRelativePose.turnDegrees);

        // Rotate forward/strafe offsets into field coordinates
        double targetX = currentPose.x()
                + (targetRelativePose.forwardInches * Math.cos(startHeading))
                + (targetRelativePose.strafeInches * Math.sin(startHeading));

        double targetY = currentPose.y()
                + (targetRelativePose.forwardInches * Math.sin(startHeading))
                - (targetRelativePose.strafeInches * Math.cos(startHeading));

        return new Pose(targetX, targetY, targetHeading);

    }

    public Path relativePath(RelativePose... targetRelativePoses) {
        if (targetRelativePoses.length == 0) {
            throw new IllegalArgumentException("Must provide at least one RelativePose.");
        }

        Pose currentPose = follower.pose();
        List<Pose> poses = new ArrayList<>();

        // 1. Add the robot's current position as the start of the Bézier curve
        poses.add(currentPose);

        // 2. Convert every RelativePose into a field-centric Pose
        // (Note: All offsets are measured relative to the starting currentPose)
        for (RelativePose rel : targetRelativePoses) {
            poses.add(relativePose(currentPose, rel));
        }

        // 3. Get the very last pose to set up linear heading interpolation
        Pose finalPose = poses.get(poses.size() - 1);

        // 4. Convert the List<Pose> to Pose[] for Paths.curve(...)
        if (poses.size() == 2) {
            return line(currentPose, finalPose).linear(currentPose, finalPose);
        }
        return Paths.curve(poses.toArray(new Pose[0])).linear(currentPose, finalPose);
    }

    public Path pathTo(Pose... targets) {
        if (targets.length == 0) {
            throw new IllegalArgumentException("Must provide at least one Pose.");
        }

        Pose currentPose = follower.pose();
        List<Pose> poses = new ArrayList<>();
        poses.add(currentPose);
        poses.addAll(Arrays.asList(targets));

        Pose finalPose = poses.get(poses.size() - 1);

        if (poses.size() == 2) {
            return line(currentPose, finalPose).linear(currentPose, finalPose);
        }
        return Paths.curve(poses.toArray(new Pose[0])).linear(currentPose, finalPose);
    }
    public Quadrant getQuadrant() {
        Pose pose = follower.pose();
        if(pose.x() > 70.75) {
            //blue
            if(pose.y() > 70.75) {
                //scoring
                return Quadrant.BLUE_SCORING;
            } else {
                //audience
                return Quadrant.BLUE_AUDIENCE;
            }
        } else {
            //red
            if(pose.y() > 70.75) {
                //scoring
                return Quadrant.RED_SCORING;
            } else {
                //audience
                return Quadrant.RED_AUDIENCE;
            }
        }
    }

    public Quadrant getAllianceQuadrant() {
        Pose pose = follower.pose();
        if(pose.y() >= 70.75) {
            if (alliance == Alliance.BLUE) {
                return Quadrant.BLUE_SCORING;
            } else {
                return Quadrant.RED_SCORING;
            }
        } else {
            if (alliance == Alliance.BLUE) {
                return Quadrant.BLUE_AUDIENCE;
            } else {
                return Quadrant.RED_AUDIENCE;
            }
        }
    }

    public void toNearestShootPos() {
        Pose targetPose = ShootPose.get(getAllianceQuadrant());
        telemetry.addData("Quadrant", getQuadrant());
        telemetry.addData("target pose", targetPose);
        Pose currentPose = follower.pose();
        Path shootPath = line(currentPose, targetPose).linear(currentPose, targetPose);
        follower.follow(shootPath);
    }
    // Accepts 1, 2, 3, or any number of RelativePoses in a single call!
    public Command driveRelative(RelativePose... targetRelativePoses) {
        return lazy(() -> follow(follower, relativePath(targetRelativePoses)));
    }

    // Accepts 1, 2, 3, or any number of Poses in a single call!
    public Command driveToPose(Pose... poses) {
        return lazy(() -> follow(follower, pathTo(poses)));
    }


    public void drive() {
        telemetry.addData("alliance from driver", alliance);
        // Yaw reset: treat the robot's current facing as "forward"
        if (gamepad1.rightStickButtonWasReleased()) {
            headingOffset = follower.pose().heading();
        }
        speedScale = gamepad1.left_bumper ? Math.floor(maxSpeed / 3) : maxSpeed;

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y * speedScale,
                -gamepad1.left_stick_x * speedScale,
                -gamepad1.right_stick_x * speedScale,
                follower.pose().heading() - headingOffset
        );

        ManualDrive.driveOrHold(follower, powers);

        // Relocalize button
        if (gamepad1.startWasPressed()) {
            Pose cornerPose = new Pose(10.5, 10.5, Math.toRadians(90));
            follower.setPose(cornerPose);
        }

        follower.update();
        updateTelemetry();
    }

    public void update() {
        follower.update();
        updateTelemetry();
    }

    private void updateTelemetry() {
        Pose robotPose = follower.pose();
        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());
        telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
    }

    public void setInitialPose() {
        follower.setPose(OpModeStorage.autonomousEndPose);
        follower.update();
    }

    public Follower getFollower() {
        return follower;
    }

}
