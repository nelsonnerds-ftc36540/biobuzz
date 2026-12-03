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

    // Defaults match Outtake.java (P, F)
    private static final double DEFAULT_P = 300;
    private static final double DEFAULT_I = 0;
    private static final double DEFAULT_D = 0;
    private static final double DEFAULT_F = 30;
    private static final double DEFAULT_TARGET = 680; // ticks per second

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

    // The hub's getVelocity() is quantized (steps of ~20 ticks/s), so we also compute a
    // finer velocity from encoder position over a sliding time window.
    private static final long WINDOW_NANOS = 100_000_000L; // 100 ms
    private final java.util.ArrayDeque<long[]> samples = new java.util.ArrayDeque<>(); // {nanos, ticks}
    private double smoothVelocity = 0;

    // Automatic ball-dip tracking: once at target, a drop of DIP_THRESHOLD or more starts a
    // dip; it ends when velocity is back within RECOVERED_TOLERANCE of target.
    private static final double DIP_THRESHOLD = 40;       // ticks/s below target
    private static final double RECOVERED_TOLERANCE = 20; // ticks/s
    private static final int HISTORY = 6;
    private enum DipState { WAITING_FOR_TARGET, AT_TARGET, DIPPING }
    private DipState dipState = DipState.WAITING_FOR_TARGET;
    private long dipStartNanos = 0;
    private double dipMinVelocity = 0;
    private final java.util.ArrayDeque<String> dipHistory = new java.util.ArrayDeque<>();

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
        double rawVelocity = outtake.getVelocity();
        updateSmoothVelocity();
        double actual = smoothVelocity;
        if (running) {
            outtake.setVelocity(target);
            peakVelocity = Math.max(peakVelocity, actual);
            updateDipTracking(target, actual);
        } else {
            outtake.setPower(0);
            resetDipTracking();
        }

        telemetry.addLine("=== Outtake PIDF Tuner ===");
        telemetry.addData("Running", running ? (halfSpeed ? "YES (50% step)" : "YES") : "NO");
        telemetry.addData("Target", "%.1f", target);
        telemetry.addData("Actual (smoothed)", "%.1f", actual);
        telemetry.addData("Actual (raw hub)", "%.1f", rawVelocity);
        telemetry.addData("Error", "%.1f", target - actual);
        telemetry.addData("Peak velocity", "%.1f", peakVelocity);
        telemetry.addData("Dip tracker", dipState == DipState.DIPPING
                ? String.format("DIPPING (min %.0f, %d ms)", dipMinVelocity,
                        (System.nanoTime() - dipStartNanos) / 1_000_000L)
                : dipState == DipState.AT_TARGET ? "at target - fire a ball" : "waiting to reach target");
        telemetry.addData("Recent dips (depth -> ms to recover)",
                dipHistory.isEmpty() ? "none yet" : String.join(" | ", dipHistory));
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
        if (changed && selected == 4) {
            resetDipTracking(); // a new target isn't a ball dip
        }

        if (gamepad1.aWasPressed()) {
            running = !running;
            halfSpeed = false;
            peakVelocity = 0;
            resetDipTracking();
            dipHistory.clear();
        }
        if (gamepad1.bWasPressed()) {
            halfSpeed = !halfSpeed;
            peakVelocity = 0;
            resetDipTracking();
        }
        if (gamepad1.yWasPressed()) {
            resetDefaults();
            applyPIDF();
        }
    }

    private void updateDipTracking(double target, double actual) {
        switch (dipState) {
            case WAITING_FOR_TARGET:
                if (Math.abs(target - actual) <= RECOVERED_TOLERANCE) {
                    dipState = DipState.AT_TARGET;
                }
                break;
            case AT_TARGET:
                if (target - actual >= DIP_THRESHOLD) {
                    dipState = DipState.DIPPING;
                    dipStartNanos = System.nanoTime();
                    dipMinVelocity = actual;
                }
                break;
            case DIPPING:
                dipMinVelocity = Math.min(dipMinVelocity, actual);
                if (Math.abs(target - actual) <= RECOVERED_TOLERANCE) {
                    long ms = (System.nanoTime() - dipStartNanos) / 1_000_000L;
                    dipHistory.addFirst(String.format("-%.0f -> %d ms", target - dipMinVelocity, ms));
                    while (dipHistory.size() > HISTORY) {
                        dipHistory.removeLast();
                    }
                    dipState = DipState.AT_TARGET;
                }
                break;
        }
    }

    private void resetDipTracking() {
        dipState = DipState.WAITING_FOR_TARGET;
    }

    private void updateSmoothVelocity() {
        long now = System.nanoTime();
        samples.addLast(new long[]{now, outtake.getCurrentPosition()});
        // Drop samples older than the window, but keep one so the span is ~WINDOW_NANOS
        while (samples.size() > 2 && now - samples.peekFirst()[0] > WINDOW_NANOS) {
            samples.removeFirst();
        }
        long[] oldest = samples.peekFirst();
        long[] newest = samples.peekLast();
        long dt = newest[0] - oldest[0];
        if (dt > 0) {
            smoothVelocity = (newest[1] - oldest[1]) * 1e9 / dt;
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
