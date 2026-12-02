package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.pedropathing.follower.Follower;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.util.ElapsedTime;

import static com.pedropathing.ivy.Scheduler.schedule;
import org.firstinspires.ftc.teamcode.Constants.Alliance;
import org.firstinspires.ftc.teamcode.Constants.Station;
import org.firstinspires.ftc.teamcode.Constants.ParkingSpot;

import java.util.List;

@Autonomous
public class UberNerdAuto extends OpMode {
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private Driver driver;
    private Intake intake;
    private Scoopy scoopy;
    private Outtake outtake;
    private Transfer transfer;
    private LimelightController limelight;
    private Alliance alliance = Alliance.BLUE;
    private ParkingSpot parkingSpot = ParkingSpot.CORNER;

    private long lastTelem = 0;
    private boolean onlyPartB = false;
    private final ElapsedTime timer = new ElapsedTime();

    private Pose sA;
    private Pose sB;
    private Pose sC;
    private Pose sG;
    private Pose sF1;
    private Pose sF2;
    private Pose sF3;
    private Pose sP1;
    private Pose sP2;
    private Pose parkingPose;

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

/*
start at B
shoot from B
go to f2
collect
go to f3
shoot from f3
go to p
*/

    public Command gatherPollen() {
        return (intake.startIntake().with(scoopy.lowerScoopy()))
                .then(Commands.waitMs(1000))
                .then(driver.driveRelative(new RelativePose(0, 6, 0)))
                .then(Commands.waitMs(2000))
                .then(driver.driveRelative(new RelativePose(6, -6, 0)))
                .then(scoopy.raiseScoopy().with(intake.stopIntake()));
    }

    public Command autoRoutinePartA() {
        // Branch taken only when the limelight has a target: shoot from C, then collect F1.
        Command shootCAndCollect = outtake.shoot(Station.C)
                .then(driver.driveToPose(sF1))
                .then(gatherPollen())
                .unless(() -> !limelight.hasTarget(driver.getAllianceQuadrant()));

        return outtake.shoot(Station.A)
                .then(driver.driveToPose(sF1, sG).with(intake.startIntake()))
                .then(Commands.waitMs(500))
                // flywheel is already at 600 from A; get it to C's speed while driving
                .then(driver.driveToPose(sC).with(outtake.spinUpNow(outtake.velocityFor(Station.C))))
                .then(shootCAndCollect)
                .then(driver.driveToPose(sP2, sB));
    }

    public Command autoRoutinePartB() {
        return driver.driveToPose(sB)
                .then(outtake.shoot(Station.B))
                .then(driver.driveToPose(sF2))
                .then(gatherPollen())
                .then(driver.driveToPose(sF3))
                .then(outtake.shoot(Station.F3));
    }

    public Command waitForTip() {
        return Commands.waitMs(26000).until(() -> limelight.hasTarget(driver.getQuadrant()));
    }

    @Override
    public void init() {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        RobotContext ctx = new RobotContext(hardwareMap, gamepad1, gamepad2, telemetry);
        driver = new Driver(ctx);
        intake = new Intake(ctx);
        scoopy = new Scoopy(ctx);
        transfer = new Transfer(ctx);
        outtake = new Outtake(ctx);
        outtake.transfer = transfer;
        outtake.intake = intake;
        limelight = new LimelightController(ctx);

        Scheduler.reset();
        follower = driver.getFollower();
        follower.update();
    }

    public void init_loop() {
        if(gamepad1.aWasPressed()) {
            alliance = Alliance.RED;
        }
        if(gamepad1.bWasPressed()) {
            alliance = Alliance.BLUE;
        }

        if(gamepad1.dpadDownWasPressed()) {
            parkingSpot = ParkingSpot.INSIDE;
        }
        if(gamepad1.dpadUpWasPressed()) {
            parkingSpot = ParkingSpot.CORNER;
        }

        if(gamepad1.dpadLeftWasPressed()) {
            onlyPartB = false;
        }
        if(gamepad1.dpadRightWasPressed()) {
            onlyPartB = true;
        }

        telemetry.addLine("Select Alliance!");
        telemetry.addLine("A for Red, B for Blue.");
        telemetry.addData("Alliance", alliance);
        telemetry.addLine("----------------------------");
        telemetry.addLine("Select Routine!");
        telemetry.addLine("DPad Left for Full Auto, DPad Right for Part B Only");
        telemetry.addData("Routine", onlyPartB ? "Part B Only" : "Full Auto");
        telemetry.addLine("----------------------------");
        telemetry.addLine("Select Parking Spot!");
        telemetry.addLine("DPad Down for Inside, DPad Up for Corner");
        telemetry.addData("Parking Spot", parkingSpot);

    }

    @Override
    public void start() {
        driver.alliance = alliance;
        sA = Station.A.forAlliance(alliance);
        sB = Station.B.forAlliance(alliance);
        sC = Station.C.forAlliance(alliance);
        sG = Station.G.forAlliance(alliance);
        sF1 = Station.F1.forAlliance(alliance);
        sF2 = Station.F2.forAlliance(alliance);
        sF3 = Station.F3.forAlliance(alliance);
        sP1 = Station.P1.forAlliance(alliance);
        sP2 = Station.P2.forAlliance(alliance);

        Station parkingStation = parkingSpot == ParkingSpot.CORNER ? Station.P1 : Station.P2;
        parkingPose = parkingStation.forAlliance(alliance);
        follower.setPose(onlyPartB ? sB : sA);   // moved up

        Command partB = autoRoutinePartB();
        Command partA = autoRoutinePartA();
        Command park = driver.driveToPose(parkingPose)
                .with(intake.stopIntake())
                .with(outtake.stopNow())
                .with(transfer.stopNow());

        timer.reset();

        if (onlyPartB) {
            schedule(waitForTip().then(Commands.conditional(
                () -> limelight.hasTarget(driver.getQuadrant()),
                partB.until(() -> timer.seconds() >= 27).then(park),
                park
            )));
        } else {
            schedule((partA.then(partB.then(park))).until(() -> timer.seconds() >= 27).then(park));
        }
    }

    @Override
    public void loop() {
        follower.update();

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));

        if (System.currentTimeMillis() - lastTelem > 100) {
            telemetry.update();
            lastTelem = System.currentTimeMillis();
        }
        Scheduler.execute();
    }

    @Override
    public void stop() {
        OpModeStorage.autonomousEndPose = follower.pose(); //saves your position in that file
        OpModeStorage.storedAlliance = alliance;
    }
}
