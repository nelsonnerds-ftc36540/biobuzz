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
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.Constants.Quadrant;
import org.firstinspires.ftc.teamcode.Constants.Alliance;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.Arrays;

public class Driver extends Subsystem {
    private final Follower follower;
    private double headingOffset = 0;

    private static final double SLOW_SCALE = 0.4;
    public double speedScale = 1;

    private double headingKp = 1.2;
    private double headingKd = 0.05;
    private double lastHeadingError = 0.0;
    private ElapsedTime headingTimer = new ElapsedTime();
    private boolean wasAutoAiming = false;

    public Alliance alliance;
    public static Pose blueScoringShoot = new Pose(88, 130, Math.toRadians(90));
    public static Pose blueAudienceShoot = new Pose(82, 9.625, Math.toRadians(270));
    public static Pose redScoringShoot = new Pose(62, 130, Math.toRadians(90));
    public static Pose redAudienceShoot = new Pose(56, 9.625, Math.toRadians(270));
    public static Vector2D redAudienceTarget = Vector2D.cartesian(57.5, 58.5);
    public static Vector2D blueAudienceTarget = Vector2D.cartesian(85, 58.5);
    public static Vector2D redScoringTarget = Vector2D.cartesian(57.5, 83);
    public static Vector2D blueScoringTarget = Vector2D.cartesian(85, 83);

    Map<Quadrant, Pose> ShootPose = Map.of(
            Quadrant.BLUE_SCORING, blueScoringShoot,
            Quadrant.BLUE_AUDIENCE, blueAudienceShoot,
            Quadrant.RED_SCORING, redScoringShoot,
            Quadrant.RED_AUDIENCE, redAudienceShoot
    );
    Map<Quadrant, Vector2D> quadToTarget = Map.of(
            Quadrant.BLUE_SCORING, blueScoringTarget,
            Quadrant.RED_SCORING, redScoringTarget,
            Quadrant.BLUE_AUDIENCE, blueAudienceTarget,
            Quadrant.RED_AUDIENCE, redAudienceTarget
    );

    public Driver(RobotContext ctx) {
        super(ctx);
        this.follower = Constants.create(hardwareMap);
        Pose currentPose = OpModeStorage.autonomousEndPose == null ? follower.pose() : OpModeStorage.autonomousEndPose;
        // adjust pose offset depending on driver's field side.
        headingOffset = alliance == Alliance.BLUE ? 90 : 270;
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
        // (All offsets are measured relative to the starting currentPose)
        for (RelativePose rel : targetRelativePoses) {
            poses.add(relativePose(currentPose, rel));
        }

        // 3. Last pose sets up linear heading interpolation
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
        if (pose.x() > 70.75) {
            // blue
            if (pose.y() > 70.75) {
                return Quadrant.BLUE_SCORING;
            } else {
                return Quadrant.BLUE_AUDIENCE;
            }
        } else {
            // red
            if (pose.y() > 70.75) {
                return Quadrant.RED_SCORING;
            } else {
                return Quadrant.RED_AUDIENCE;
            }
        }
    }

    public Quadrant getAllianceQuadrant() {
        Pose pose = follower.pose();
        if (pose.y() >= 70.75) {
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
        drive(false);
    }

    public void drive(boolean autoAim) {
        // Relocalize (Back, not Start: Start is used for gamepad registration).
        // Done BEFORE driveOrHold, and re-holds at the new pose so the follower
        // doesn't chase its old hold target across the field.
        if (gamepad1.backWasPressed()) {
            Pose cornerPose = new Pose(10.5, 10.5, Math.toRadians(90));
            follower.setPose(cornerPose);
            follower.update();
            follower.hold(cornerPose);
            updateTelemetry();
            return;
        }
        follower.update();
        Pose currentPose = follower.pose();

        // Yaw reset: treat the robot's current facing as "forward" (only affects translation stick)
        if (gamepad1.rightStickButtonWasReleased()) {
            resetYaw();
        }
        speedScale = gamepad1.left_bumper ? SLOW_SCALE : 1;

        double turnPower;

        if (autoAim) {
            Vector2D target = quadToTarget.get(getAllianceQuadrant());
            double targetX = target.x();
            double targetY = target.y();

            // Angle from robot to target, rotated 180 degrees (+ Math.PI) so the BACK faces the target
            double targetHeading = Math.atan2(targetY - currentPose.y(), targetX - currentPose.x()) + Math.PI;

            double headingError = org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.normalizeRadians(
                    targetHeading - currentPose.heading()
            );

            // Reset derivative state on the first loop autoAim turns on to avoid a sudden spike
            if (!wasAutoAiming) {
                lastHeadingError = headingError;
                headingTimer.reset();
            }

            double dt = Math.max(headingTimer.seconds(), 1e-4);
            headingTimer.reset();
            double errorRate = (headingError - lastHeadingError) / dt;
            lastHeadingError = headingError;

            turnPower = com.qualcomm.robotcore.util.Range.clip(
                    (headingError * headingKp) + (errorRate * headingKd),
                    -1.0,
                    1.0
            );
        } else {
            turnPower = -gamepad1.right_stick_x * speedScale;
        }
        wasAutoAiming = autoAim;

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y * speedScale,
                -gamepad1.left_stick_x * speedScale,
                turnPower,
                currentPose.heading() - headingOffset
        );

        ManualDrive.driveOrHold(follower, powers);

        updateTelemetry();

        // Debug: watch these on the first few loops
        telemetry.addData("follower manual / idle", follower.manual() + " / " + follower.idle());
        telemetry.addData("vel", follower.velocity().toVector2D().magnitude());
    }

    public void update() {
        follower.update();
        updateTelemetry();
    }

    public void resetYaw () {
        Pose currentPose = follower.pose();
        headingOffset = currentPose.heading();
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