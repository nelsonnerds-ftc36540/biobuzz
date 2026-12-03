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
    private boolean intakeWasRunning = false; // intake state to restore when a purge ends

    // Only save our pose on stop() if the OpMode actually ran (not just init -> stop).
    private boolean hasStarted = false;


    public enum State {
        DRIVE,
        SHOOT
    }

    public static State state = State.DRIVE;

    @Override
    public void init() {
        // `state` is static, so it survives between runs. Always start a run in DRIVE.
        state = State.DRIVE;
        purging = false;
        hasStarted = false;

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
        shootController = new ShootController(telemetry, driver, outtake, limelight, transfer, gamepad1);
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
        hasStarted = true;
        if (alliance == null) {
            alliance = Alliance.RED; // just a default if init didn't work
        }
        driver.alliance = alliance;
        if (OpModeStorage.autonomousEndPose == null) {
            OpModeStorage.autonomousEndPose = Constants.Station.A.forAlliance(alliance);
        }
        driver.setInitialPose();
    }

    // Called every loop, in every state:
    //  - the button is polled even during SHOOT so a press there can't latch and fire a purge later
    //    (wasPressed() remembers presses made while nobody was polling it), but it only
    //    *starts* a purge in DRIVE
    //  - the 0.5s timeout is checked even if we've left DRIVE, so the intake/transfer can't get stuck in reverse
    public void purge() {
        boolean pressed = gamepad1.dpadDownWasPressed();
        if (pressed && state == State.DRIVE) {
            if (!purging) {
                intakeWasRunning = intake.isRunning();
                purging = true;
            }
            purgeTimer.reset();
            intake.start(-1);
            transfer.start(-1);
        }
        if (purging && purgeTimer.seconds() >= .5) {
            endPurge();
        }
    }

    // Stop reversing and put the intake back how the driver had it before the purge.
    private void endPurge() {
        if (!purging) return;
        transfer.stop();
        if (intakeWasRunning) {
            intake.start();
        } else {
            intake.stop();
        }
        purging = false;
    }

    @Override
    public void loop() {
        telemetry.addData("Current State", state);

        // These work in both states
        scoopy.run();   // left bumper: toggle scoopy
        intake.run();   // left trigger: toggle intake
        purge();        // dpad down: purge (starts in DRIVE only; see purge())

        switch (state) {
            case DRIVE:
                driver.drive();
                // right trigger: enter LOCKING (auto-aim + flywheel on)
                if (gamepad1.rightTriggerWasPressed()) {
                    endPurge(); // don't carry a half-finished purge into SHOOT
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

    @Override
    public void stop() {
        // Remember where we ended so a restarted tele doesn't snap back to the old auto pose.
        if (hasStarted && driver != null) {
            OpModeStorage.autonomousEndPose = driver.getFollower().pose();
            OpModeStorage.storedAlliance = alliance;
        }
    }

}