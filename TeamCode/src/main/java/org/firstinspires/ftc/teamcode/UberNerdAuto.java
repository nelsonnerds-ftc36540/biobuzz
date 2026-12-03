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
    private enum Routine {
        PART_A,
        PART_B,
        SOLO_AUTO_FULL,
        PART_A_WITH_HELPER_SHOT,
        PARK_ONLY;

        private static final Routine[] VALUES = values();

        public Routine next() {
            return VALUES[(ordinal() + 1) % VALUES.length];
        }

        public Routine previous() {
            return VALUES[(ordinal() - 1 + VALUES.length) % VALUES.length];
        }
    }

    private Routine selectedRoutine = Routine.SOLO_AUTO_FULL;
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

    // Only save the end pose in stop() if the OpMode actually ran (not just init -> stop).
    private boolean hasStarted = false;

    // What init_loop last set the follower pose to, so we only re-set it when the selection changes.
    private Station poseStation = null;
    private Alliance poseAlliance = null;

    private String stage = "init";
    private Command mark(String name) { return Commands.instant(() -> stage = name); }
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
                .then(Commands.waitMs(500))
                .then(driver.driveRelative(new RelativePose(0, 7, 0)))
                .then(driver.driveRelative(new RelativePose(0, -1, 0)))
                .then(driver.driveRelative(new RelativePose(0, 1, 0)))
                .then(Commands.waitMs(750))
                .then(driver.driveRelative(new RelativePose(0, -7, 0)))
                .then(scoopy.raiseScoopy().with(intake.stopIntake()));
    }

    public Command autoRoutinePartA() {
        // Branch taken only when the limelight has a target: shoot from C, then collect F1.
        Command shootCAndCollect = Commands.conditional(
                () -> limelight.hasTarget(driver.getAllianceQuadrant()),
                mark("shooting C")
                        .then(outtake.shoot(Station.C))
                        .then(mark("driving F1"))
                        .then(driver.driveToPose(sF1))
                        .then(mark("gathering"))
                        .then(gatherPollen()),
                mark("no target at C, skipping"));

        return mark("shooting A")
                .then(outtake.shoot(Station.A))
                .then(mark("driving F1/G"))
                .then(driver.driveToPose(sF1, sG).with(intake.startIntake()))
                .then(Commands.waitMs(500))
                .then(mark("driving C"))
                .then(driver.driveToPose(sC).with(outtake.spinUpNow(outtake.velocityFor(Station.C))))
                .then(mark("at C"))
                //I THINK THE LIMELIGHT JUST DOESN"T HAVE TIME TO GET THE READING HERE> NEED TO PAUSE 250 MS
                .then(Commands.waitMs(250))
                .then(shootCAndCollect)
                .then(mark("C branch done"));
    }

    public Command autoRoutinePartBHelper() {
        return (driver.driveToPose(sP2, sF3)
                .with(outtake.spinUpNow(outtake.velocityFor(Station.F3))))
                .then(outtake.shoot(Station.F3));
    }

    public Command autoRoutinePartB() {
        return outtake.shoot(Station.B)
                .then(driver.driveToPose(sF2))
                .then(gatherPollen())
                .then(driver.driveToPose(sF3))
                .then(outtake.shoot(Station.F3));
    }

    // Where the robot is placed for each routine: A for the A-start routines, B for the rest.
    private Station startStationFor(Routine routine) {
        switch (routine) {
            case PART_B:
            case PARK_ONLY:
                return Station.B;
            default:
                return Station.A;
        }
    }

    public Command waitForTip() {
        return Commands.waitMs(29000).until(() -> limelight.hasTarget(driver.getQuadrant()));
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
            selectedRoutine = selectedRoutine.previous();
        }
        if(gamepad1.dpadRightWasPressed()) {
            selectedRoutine = selectedRoutine.next();
        }

        telemetry.addLine("Select Alliance!");
        telemetry.addLine("A for Red, B for Blue.");
        telemetry.addData("Alliance", alliance);
        telemetry.addLine("----------------------------");
        telemetry.addLine("Select Routine!");
        telemetry.addLine("Scroll DPad Left/Right to select routine.");
        telemetry.addData("Routine", selectedRoutine);
        telemetry.addLine("----------------------------");
        telemetry.addLine("Select Parking Spot!");
        telemetry.addLine("DPad Down for Inside, DPad Up for Corner");
        telemetry.addData("Parking Spot", parkingSpot);

        // Set the follower to the start pose for the current alliance + routine (only when that
        // selection changes), then keep updating so a bump during init shows up in the pose below.
        Station startStation = startStationFor(selectedRoutine);
        if (startStation != poseStation || alliance != poseAlliance) {
            follower.setPose(startStation.forAlliance(alliance));
            poseStation = startStation;
            poseAlliance = alliance;
        }
        follower.update();

        telemetry.addLine("----------------------------");
        telemetry.addData("Start station", startStation);
        telemetry.addData("Start X", follower.pose().x());
        telemetry.addData("Start Y", follower.pose().y());
        telemetry.addData("Start Heading", Math.toDegrees(follower.pose().heading()));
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

        limelight.lookAtHive();

        Station parkingStation = parkingSpot == ParkingSpot.CORNER ? Station.P1 : Station.P2;
        parkingPose = parkingStation.forAlliance(alliance);

        Command partB = autoRoutinePartB();
        Command partA = autoRoutinePartA();
        Command partBHelper = autoRoutinePartBHelper();
        Command linkAtoB = driver.driveToPose(sP2, sB);
        Command park = driver.driveToPose(parkingPose)
                .with(intake.stopIntake())
                .with(outtake.stopNow())
                .with(transfer.stopNow());

        hasStarted = true;
        timer.reset();

        // Same pose init_loop set; re-applied here in case init_loop never ran.
        follower.setPose(startStationFor(selectedRoutine).forAlliance(alliance));

        // The routines below do NOT include park: it is appended exactly once, after the routine
        // finishes or the time cutoff hits (see schedule(...) below).
        Command doNothing = Commands.instant(() -> {});
        Command selectedRoutineCommand = doNothing;
        switch (selectedRoutine){
            case PART_A:
                selectedRoutineCommand = partA;
                break;
            case PART_B:
                // No target after waiting: do nothing here and fall through to park.
                selectedRoutineCommand = waitForTip().then(Commands.conditional(
                        () -> limelight.hasTarget(driver.getQuadrant()),
                        partB,
                        doNothing
                ));
                break;
            case SOLO_AUTO_FULL:
                selectedRoutineCommand = partA
                        .then(linkAtoB
                                .with(outtake.spinUpNow(outtake.velocityFor(Station.B))))
                        .then(partB);
                break;
            case PART_A_WITH_HELPER_SHOT:
                selectedRoutineCommand = partA.then(partBHelper);
                break;
            case PARK_ONLY:
                break;
            default:
                break;
        }

        schedule(selectedRoutineCommand.until(() -> timer.seconds() >= 27).then(park));

    }

    @Override
    public void loop() {
        follower.update();

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Stage", stage);
        telemetry.addData("Follower idle", follower.idle());
        telemetry.addData("Flywheel", outtake.velocity());
        telemetry.addData("Time", timer.seconds());
        telemetry.addData("quadrant", driver.getAllianceQuadrant());
        telemetry.addData("targets?", limelight.hasTarget(driver.getAllianceQuadrant()));
        telemetry.addData("wanted", limelight.tagsByQuadrant.get(driver.getAllianceQuadrant()));
        telemetry.addData("limelightResult", limelight.limelight.getLatestResult());

        if (System.currentTimeMillis() - lastTelem > 100) {
            telemetry.update();
            lastTelem = System.currentTimeMillis();
        }
        Scheduler.execute();
    }

    @Override
    public void stop() {
        // If we never started (init -> stop, or init() failed) the follower pose is just the
        // init-time guess, and follower may be null; don't overwrite what tele would fall back on.
        if (!hasStarted || follower == null) {
            return;
        }
        OpModeStorage.autonomousEndPose = follower.pose(); //saves your position in that file
        OpModeStorage.storedAlliance = alliance;
    }
}
