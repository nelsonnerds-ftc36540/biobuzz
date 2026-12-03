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
    public final double nectarVel = 680;
    public Transfer transfer;
    public Intake intake;

    private static final double F = 32.5; // start near 32767 / maxTicksPerSec
    private static final double P = 90;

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
        return station == Constants.Station.C ? 680 : 680;
//        return station == Constants.Station.C ? 650 : 600;
    }

    public Command spinUpNow(double vel) {
        return Commands.instant(() -> spinUp(vel));
    }

    public void halt() { stop(); }
    public double velocity() { return outtakeMotor.getVelocity(); }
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
                        Commands.instant(() -> {})))
                .then(stopNow());
    }

    public Command stopNow() {
        return Commands.instant(this::stop);
    }
}