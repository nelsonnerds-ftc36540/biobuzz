package org.firstinspires.ftc.teamcode;


import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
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
    private Constants.Alliance alliance;

     enum State {
        DRIVE,
        SHOOT
    }

    State state = State.DRIVE;

    private boolean outtakerunning  = false;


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
//        alliance = OpModeStorage.storedAlliance;

    }

    public void init_loop() {

        if (gamepad1.aWasPressed())  alliance = Alliance.RED;
        if (gamepad1.bWasPressed())  alliance = Alliance.BLUE;
        driver.alliance = alliance;

//            if(gamepad1.dpadUpWasPressed() && driver.maxSpeed < 1) {
//                driver.maxSpeed += 0.1;
//            }
//            if(gamepad1.dpadDownWasPressed() && driver.maxSpeed > 0.1) {
//                driver.maxSpeed -= 0.1;
//            }
        telemetry.addLine("Select Alliance!");
        telemetry.addLine("A for Red, B for Blue.");
        telemetry.addData("Alliance", alliance == null ? "NOT SET!" : alliance);
//            telemetry.addLine("Select Speed!");
//            telemetry.addLine("DPad Up and Down for Speed.");
//            telemetry.addData("Speed", driver.maxSpeed);
    }

    @Override
    public void start(){
        if (alliance == null) {
            alliance = Alliance.RED; // just a default if init didn't work
        }
        driver.alliance = alliance;
//        if (OpModeStorage.autonomousEndPose == null) {
        OpModeStorage.autonomousEndPose = Constants.Station.A.forAlliance(alliance);
//        }
        driver.setInitialPose();
    }
    @Override
    public void loop() {
        telemetry.addData("Current State", state);
        switch (state) {
            case DRIVE:
                driver.drive();
                intake.run();
                transfer.run();
                if (gamepad1.leftStickButtonWasPressed()) {
                    outtakerunning = !outtakerunning;
                }
                if (outtakerunning) {
                    outtake.run();
                }
                scoopy.run();
                if (gamepad1.right_trigger_pressed && gamepad1.left_trigger_pressed) {
                    shootController.startShootSequence(gamepad1.y);
                    state = State.SHOOT;
                }
                break;
            case SHOOT:
                shootController.update();
                if (shootController.state == ShootController.ShootState.INACTIVE) {
                    state = State.DRIVE;
                    outtake.spinUp(0);
                }
                if (gamepad1.b) {
                    shootController.abort();
                    state = State.DRIVE;
                    outtake.spinUp(0);
                }
                break;
        }
        telemetry.update();
    }

}