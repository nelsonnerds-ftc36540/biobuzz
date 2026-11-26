package org.firstinspires.ftc.teamcode;


import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.Constants.Alliance;

import java.util.List;

@TeleOp(name = "Nerds TeleOp (Pedro)")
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
        shootController = new ShootController(telemetry, driver, outtake, limelight, transfer, intake);
        alliance = OpModeStorage.storedAlliance;

    }

    public void init_loop() {
        if(alliance == null) {
            if(gamepad1.a) {
                alliance = Alliance.RED;
            }
            if(gamepad1.b) {
                alliance = Alliance.BLUE;
            }
            telemetry.addLine("Select Alliance!");
            telemetry.addLine("A for Red, B for Blue.");
            telemetry.addData("Alliance", alliance);
        }
    }

    @Override
    public void start(){
        driver.alliance = alliance;
        if (OpModeStorage.autonomousEndPose == null) {
            OpModeStorage.autonomousEndPose = Constants.Station.A.forAlliance(alliance);
        }
        driver.setInitialPose();
    }
    private boolean outtakerunning  = false;
    @Override
    public void loop() {
        telemetry.addData("Current State", state);
        switch (state) {
            case DRIVE:
                driver.drive();
                intake.run();
                transfer.run();
//                if (gamepad1.leftTriggerWasPressed()) {
//                    outtakerunning = !outtakerunning;
//                }
//                if (outtakerunning) {
//                    outtake.run();
//                }
//                scoopy.run();
//                limelight.run();

                if (gamepad1.right_stick_button && gamepad1.left_stick_button) {
                    shootController.startShootSequence();
                    state = State.SHOOT;
                }
                break;
            case SHOOT:
                shootController.update();
                if (shootController.state == ShootController.ShootState.INACTIVE) {
                    state = State.DRIVE;
                }
                if (gamepad1.rightStickButtonWasPressed() && gamepad1.left_stick_button) {
                    state = State.DRIVE;
                }
                break;
        }
        telemetry.update();
    }

}