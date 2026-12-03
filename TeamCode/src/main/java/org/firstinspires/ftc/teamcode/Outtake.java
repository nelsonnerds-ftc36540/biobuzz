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
    public final double pollenVel = 680; // ticks per second
    public final double nectarVel = 680;
    public Transfer transfer;
    public Intake intake;

    private static final double F = 30; // start near 32767 / maxTicksPerSec
    private static final double P = 300;

    public Outtake(RobotContext ctx) {
        super(ctx);
        outtakeMotor = ctx.hardwareMap.get(DcMotorEx.class, "outtake");
        outtakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        // Used when we stop in RUN_WITHOUT_ENCODER (see stop()): let the flywheel coast down.
        outtakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        applyPIDF();
    }

    private void applyPIDF() {
        outtakeMotor.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(P, 0, 0, F)
        );
    }

    public void spinUp(double targetVelocity) {
        // stop() leaves the motor in RUN_WITHOUT_ENCODER so it can coast; switch back to
        // closed-loop velocity control (and re-apply PIDF to be safe) before commanding a speed.
        if (outtakeMotor.getMode() != DcMotor.RunMode.RUN_USING_ENCODER) {
            outtakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            applyPIDF();
        }
        outtakeMotor.setVelocity(targetVelocity);
    }

    public boolean isSpunUp(double targetVelocity) {
        return Math.abs(outtakeMotor.getVelocity() - targetVelocity) < 30; // ticks/s tolerance
    }

    // Coast to a stop instead of commanding velocity 0. In RUN_USING_ENCODER, setPower(0) (and
    // setVelocity(0)) is still closed-loop velocity control targeting 0, which actively brakes the
    // flywheel. Open-loop zero power with FLOAT lets it spin down on its own.
    private void stop(){
        outtakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtakeMotor.setPower(0);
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