package org.firstinspires.ftc.teamcode;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.pedropathing.ivy.commands.Commands;

public class Intake extends Subsystem{
    private final DcMotor intake;
    private boolean intaking = false;
    private double intakeSpeed = 0.8;

    public Intake(RobotContext ctx) {
        super(ctx);
        intake = ctx.hardwareMap.get(DcMotor.class, "intake");
        intake.setDirection(DcMotor.Direction.REVERSE);
    }
    public void start(){
        intake.setPower(intakeSpeed);
        intaking = true;
    }
    public void stop(){
        intake.setPower(0);
        intaking = false;
    }
    public void run() {
        if (gamepad1.aWasPressed()) {
            if (intaking) {
                stop();
            } else {
                start();
            }
        }
        telemetry.addData("Intake Active", intaking);
    }
    public Command startIntake() { return Commands.instant(this::start); }
    public Command stopIntake() { return Commands.instant(this::stop); }
}

