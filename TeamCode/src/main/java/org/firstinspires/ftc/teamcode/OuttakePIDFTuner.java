package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

/**
 * Live velocity PIDF tuner for the outtake flywheel.
 *
 * Controls (gamepad1):
 *   D-pad up / down    : select parameter (P, I, D, F, Target velocity)
 *   D-pad right / left : increase / decrease selected parameter
 *   Right / left bumper: step size x10 / /10
 *   A                  : spin up to target / stop
 *   B                  : step test - jump between target and 50% of target
 *   Y                  : reset all values to the defaults below
 *
 * Tuning tips:
 *   1. Set I = D = 0 and P = 0. Raise F until actual velocity is just under target.
 *   2. Raise P until it reaches target quickly without oscillating.
 *   3. Add a little D only if it overshoots/oscillates; I is rarely needed.
 *   4. Copy the values from the "Copy into Outtake.java" line into Outtake.java.
 *
 * Add @Disabled above @TeleOp to hide this from the Driver Station for comp.
 */
@TeleOp(name = "Outtake PIDF Tuner", group = "Tuning")
public class OuttakePIDFTuner extends OpMode {

    // Defaults match Outtake.java
    private static final double DEFAULT_P = 90;
    private static final double DEFAULT_I = 0;
    private static final double DEFAULT_D = 0;
    private static final double DEFAULT_F = 32.5;
    private static final double DEFAULT_TARGET = 620; // ticks per second

    private static final String[] NAMES = {"P", "I", "D", "F", "Target velocity"};
    // Base step per parameter (multiplied by stepScale)
    private static final double[] BASE_STEPS = {1, 0.1, 0.1, 0.1, 10};

    private DcMotorEx outtake;

    private final double[] values = new double[5];
    private int selected = 0;
    private double stepScale = 1;

    private boolean running = false;
    private boolean halfSpeed = false;
    private double peakVelocity = 0;

    @Override
    public void init() {
        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtake.setDirection(DcMotorSimple.Direction.REVERSE);
        resetDefaults();
        applyPIDF();
    }

    @Override
    public void loop() {
        handleInput();

        double target = currentTarget();
        double actual = outtake.getVelocity();
        if (running) {
            outtake.setVelocity(target);
            peakVelocity = Math.max(peakVelocity, actual);
        } else {
            outtake.setPower(0);
        }

        telemetry.addLine("=== Outtake PIDF Tuner ===");
        telemetry.addData("Running", running ? (halfSpeed ? "YES (50% step)" : "YES") : "NO");
        telemetry.addData("Target", "%.1f", target);
        telemetry.addData("Actual", "%.1f", actual);
        telemetry.addData("Error", "%.1f", target - actual);
        telemetry.addData("Peak velocity", "%.1f", peakVelocity);
        telemetry.addLine();

        for (int i = 0; i < values.length; i++) {
            telemetry.addData((i == selected ? "> " : "  ") + NAMES[i], "%.3f", values[i]);
        }
        telemetry.addData("Step", "%.3f (x%s)", BASE_STEPS[selected] * stepScale, stepScale);
        telemetry.addLine();
        telemetry.addData("Copy into Outtake.java",
                "P=%.3f  I=%.3f  D=%.3f  F=%.3f  target=%.0f",
                values[0], values[1], values[2], values[3], values[4]);
        telemetry.update();
    }

    @Override
    public void stop() {
        outtake.setPower(0);
    }

    private void handleInput() {
        if (gamepad1.dpadUpWasPressed()) {
            selected = (selected + values.length - 1) % values.length;
        }
        if (gamepad1.dpadDownWasPressed()) {
            selected = (selected + 1) % values.length;
        }

        if (gamepad1.rightBumperWasPressed()) {
            stepScale = Math.min(stepScale * 10, 100);
        }
        if (gamepad1.leftBumperWasPressed()) {
            stepScale = Math.max(stepScale / 10, 0.01);
        }

        double step = BASE_STEPS[selected] * stepScale;
        boolean changed = false;
        if (gamepad1.dpadRightWasPressed()) {
            values[selected] += step;
            changed = true;
        }
        if (gamepad1.dpadLeftWasPressed()) {
            values[selected] = Math.max(0, values[selected] - step);
            changed = true;
        }
        if (changed && selected < 4) {
            applyPIDF();
        }

        if (gamepad1.aWasPressed()) {
            running = !running;
            halfSpeed = false;
            peakVelocity = 0;
        }
        if (gamepad1.bWasPressed()) {
            halfSpeed = !halfSpeed;
            peakVelocity = 0;
        }
        if (gamepad1.yWasPressed()) {
            resetDefaults();
            applyPIDF();
        }
    }

    private double currentTarget() {
        return halfSpeed ? values[4] * 0.5 : values[4];
    }

    private void resetDefaults() {
        values[0] = DEFAULT_P;
        values[1] = DEFAULT_I;
        values[2] = DEFAULT_D;
        values[3] = DEFAULT_F;
        values[4] = DEFAULT_TARGET;
    }

    private void applyPIDF() {
        outtake.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(values[0], values[1], values[2], values[3])
        );
    }
}
