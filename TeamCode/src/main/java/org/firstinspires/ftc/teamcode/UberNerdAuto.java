package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.pedropathing.follower.Follower;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import org.firstinspires.ftc.teamcode.Constants.Alliance;
import org.firstinspires.ftc.teamcode.Constants.Quadrant;

import java.util.Map;

@Autonomous
public class UberNerdAuto extends OpMode {
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private Driver driver;
    private Intake intake;
    private Scoopy scoopy;
    private Outtake outtake;
    private LimelightController limelight;
    private Quadrant quadrant;
    private Alliance alliance;
    Map<Constants.Alliance, Pose> AllianceToStartPose = Map.of(
            Alliance.BLUE, Driver.blueScoringShoot,
            Alliance.RED, Driver.redAudienceShoot
    );

    // FACING FLOWER
    private final Pose facingRedScoringSideFlower = poseFactory.of(23, 48, 180);

    // SHOOTING BACK BLUE
    private final Pose shootingRedAudienceSideHive = poseFactory.of(56, 123, 90);
    private final Pose point4Control1 = poseFactory.of(13.6221, 82.4561, 0);

/*
shoot from A
go to G
collect
go to C
if(!limelightController.hasTarget(quadrant)) {
    shoot from C
    go to f1
    collect
    if(!limelightController.hasTarget(quadrant)) {
            go to C
            shoot from C
    }
} else {
    go to B
    shoot from B
    go to f2
    collect
    go to f3
    shoot from f3
}
go to p
*/

    public Path facingRedScoringSideFlowerToShootingRedAudienceSideHive() {
        return Paths.curve(facingRedScoringSideFlower, point4Control1, shootingRedAudienceSideHive).linear(facingRedScoringSideFlower, shootingRedAudienceSideHive);
    }

    public Command gatherPollen() {
        return (intake.startIntake().with(scoopy.lowerScoopy()))
                .then(Commands.waitMs(1000))
                .then(driver.driveRelative(new RelativePose(4.5, 0, 0)))
                .then(Commands.waitMs(2000))
                .then(driver.driveRelative(new RelativePose(-4.5, 0, 0)))
                .then(scoopy.raiseScoopy().with(intake.stopIntake()));
    }
    public Command autoRoutine() {
        return driver.driveRelative(
                new RelativePose(46, -18.5,  0),
                new RelativePose(47,  0, 0)
        ).with(Commands.waitMs(700).then(intake.startIntake()));
    }

    @Override
    public void init() {
        RobotContext ctx = new RobotContext(hardwareMap, gamepad1, gamepad2, telemetry);
        driver = new Driver(ctx);
        intake = new Intake(ctx);
        scoopy = new Scoopy(ctx);
        outtake = new Outtake(ctx);
        limelight = new LimelightController(ctx);

        Scheduler.reset();
        follower = driver.getFollower();
        follower.update();

    }

    public void init_loop() {
        if(gamepad1.a) {
            alliance = Alliance.RED;
            quadrant = Quadrant.RED_AUDIENCE;
        }
        if(gamepad1.b) {
            alliance = Alliance.BLUE;
            quadrant = Quadrant.BLUE_SCORING;
        }
        telemetry.addLine("Select Alliance!");
        telemetry.addLine("A for Red, B for Blue.");
        telemetry.addData("Alliance", alliance);
    }

    @Override
    public void start() {
        schedule(autoRoutine());
        follower.setPose(AllianceToStartPose.get(alliance));
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.update();
    }

    @Override
    public void stop() {
        OpModeStorage.autonomousEndPose = follower.pose(); //saves your position in that file
        OpModeStorage.storedAlliance = alliance;
    }
}
