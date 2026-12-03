package org.firstinspires.ftc.teamcode;


import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Constants.Alliance;

import java.util.List;
import java.util.concurrent.Callable;

@TeleOp
public class UberNerdTele extends OpMode {

    private Driver driver;
    private Intake intake;
    private Scoopy scoopy;
    private Outtake outtake;
    private Transfer transfer;

    private LimelightController limelight;
    private ShootController shootController;
    private Alliance alliance;

    ElapsedTime purgeTimer = new ElapsedTime();
    boolean purging = false;


    public enum State {
        DRIVE,
        SHOOT
    }

    public static State state = State.DRIVE;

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
        outtake = new Outtake(ctx);
        transfer = new Transfer(ctx);
        limelight = new LimelightController(ctx);
        shootController = new ShootController(telemetry, driver, outtake, limelight, transfer, intake, gamepad1);
        alliance = OpModeStorage.storedAlliance;
    }

    public void init_loop() {

        if (gamepad1.aWasPressed())  alliance = Alliance.RED;
        if (gamepad1.bWasPressed())  alliance = Alliance.BLUE;
        driver.alliance = alliance;

        telemetry.addLine("Select Alliance!");
        telemetry.addLine("A (Cross) for Red, B (Circle) for Blue.");
        telemetry.addData("Alliance", alliance == null ? "NOT SET!" : alliance);
    }

    @Override
    public void start(){
        if (alliance == null) {
            alliance = Alliance.RED; // just a default if init didn't work
        }
        driver.alliance = alliance;
        if (OpModeStorage.autonomousEndPose == null) {
            OpModeStorage.autonomousEndPose = Constants.Station.A.forAlliance(alliance);
        }
        driver.setInitialPose();
    }

    public void purge() {
        if (gamepad1.dpadDownWasPressed()) {
            purging = true;
            purgeTimer.reset();
            intake.start(-1);
            transfer.start(-1);
        }
        if (purgeTimer.seconds() >= .5 && purging) {
            intake.stop();
            transfer.stop();
            purging = false;
        }
    }

    @Override
    public void loop() {
        telemetry.addData("Current State", state);

        // These work in both states
        scoopy.run();   // left bumper: toggle scoopy
        intake.run();   // left trigger: toggle intake

        switch (state) {
            case DRIVE:
                driver.drive();
                purge();
                // right trigger: enter LOCKING (auto-aim + flywheel on)
                if (gamepad1.rightTriggerWasPressed()) {
                    shootController.startShootSequence(gamepad1.y); // hold Triangle for nectar
                    state = State.SHOOT;
                }
                break;
            case SHOOT:
                shootController.update();
                // right trigger again: exit LOCKING (flywheel + transfer off)
                if (gamepad1.rightTriggerWasPressed()) {
                    shootController.abort();
                }
                break;
        }
        telemetry.update();
    }

}