package org.firstinspires.ftc.teamcode;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

// pollen power is 0.65
//

public class Outtake extends Subsystem {

    private final DcMotorEx outtakeMotor;
    public final double pollenVel = 650; // ticks per second
    public final double nectarVel = 650;
    private double curTargetVel = pollenVel;
    public double curVel;
    public Transfer transfer;
    public Intake intake;

    double[] stepSizes = {10, 1, 0.1, 0.01, 0.001};
    int stepIndex = 1;
    double F = 32.5; // start near 32767 / maxTicksPerSec
    double P = 90;

    public Outtake(RobotContext ctx) {
        super(ctx);
        outtakeMotor = ctx.hardwareMap.get(DcMotorEx.class, "outtake");
        outtakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        applyPIDF();
    }

    private void applyPIDF() {
        outtakeMotor.setPIDFCoefficients(
            DcMotor.RunMode.RUN_USING_ENCODER,
            new PIDFCoefficients(P, 0, 0, F)
        );
    }

    public void run() {
        boolean changed = false;

        if (gamepad1.yWasPressed()) {
            curTargetVel = (curTargetVel == pollenVel) ? nectarVel : pollenVel;
        }
        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }
        if (gamepad1.dpadRightWasPressed())   { F += stepSizes[stepIndex]; changed = true; }
        if (gamepad1.dpadLeftWasPressed())    { F -= stepSizes[stepIndex]; changed = true; }
        if (gamepad1.dpadUpWasPressed())      { P += stepSizes[stepIndex]; changed = true; }
        if (gamepad1.dpadDownWasPressed())    { P -= stepSizes[stepIndex]; changed = true; }
        if (gamepad1.leftBumperWasPressed())  {curTargetVel -= 10;}
        if (gamepad1.rightBumperWasPressed()) {curTargetVel += 10;}

        if (changed) applyPIDF();

        outtakeMotor.setVelocity(curTargetVel); // ticks/sec, not setPower

        curVel = outtakeMotor.getVelocity();
        double error = curTargetVel - curVel;

        telemetry.addData("Target Velocity", curTargetVel);
        telemetry.addData("Actual Velocity", curVel);
        telemetry.addData("Error", error);
        telemetry.addLine("-----------");
        telemetry.addData("P", P);
        telemetry.addData("F", F);
        telemetry.addData("Step Size", stepSizes[stepIndex]);
    }

    public void spinUp(double targetVelocity) {
        outtakeMotor.setVelocity(targetVelocity);
        telemetry.addData("Outtake Speed (Target)", targetVelocity);
        telemetry.addData("Outtake Speed (Actual)", outtakeMotor.getVelocity());
    }

    public boolean isSpunUp(double targetVelocity) {
        return Math.abs(outtakeMotor.getVelocity() - targetVelocity) < 30; // ticks/s tolerance
    }

    private void stop(){
        spinUp(0);
    }

    public double velocityFor(Constants.Station station) {
        return station == Constants.Station.C ? 660 : 620;
//        return station == Constants.Station.C ? 650 : 600;
    }

    public Command spinUpNow(double vel) {
        return Commands.instant(() -> spinUp(vel));
    }

    public void halt() { stop(); }

    public Command shoot(Constants.Station station) {
        double targetVelocity = velocityFor(station);

        Command waitForSpeed = Commands.waitMs(5000).until(() -> isSpunUp(targetVelocity));

        Command feed = Commands.instant(() -> { transfer.start(); intake.start(); })
                .then(Commands.waitMs(3000))
                .then(transfer.stopNow())
                .then(intake.stopIntake());

        return Commands.instant(() -> spinUp(targetVelocity))
                .then(waitForSpeed)
                .then(Commands.waitMs(300))
                .then(Commands.conditional(
                        () -> isSpunUp(targetVelocity),
                        feed,
                        Commands.instant(() -> {})));
        // no stop() at the end anymore
    }

    public Command stopNow() {
        return Commands.instant(this::stop);
    }
}
