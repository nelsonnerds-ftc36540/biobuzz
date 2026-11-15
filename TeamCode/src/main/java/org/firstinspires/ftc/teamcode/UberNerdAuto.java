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

@Autonomous
public class UberNerdAuto extends OpMode {
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private Driver driver;
    private Intake intake;
    private Scoopy scoopy;
    private Outtake outtake;
    private LimelightController limelight;

    // FACING FLOWER
    private final Pose facingRedScoringSideFlower = poseFactory.of(23, 48, 180);

    // SHOOTING BACK BLUE
    private final Pose shootingRedAudienceSideHive = poseFactory.of(56, 123, 90);
    private final Pose point4Control1 = poseFactory.of(13.6221, 82.4561, 0);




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
    public Command soloAutoRoutine() {
        return sequential(
                driver.driveRelative(new RelativePose(30.9,-23, 90)),
                gatherPollen(),
                driver.driveRelative(new RelativePose())

        );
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

    @Override
    public void start() {
        schedule(soloAutoRoutine());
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
    }
}
