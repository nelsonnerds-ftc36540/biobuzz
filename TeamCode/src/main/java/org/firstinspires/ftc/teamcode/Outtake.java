package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

// pollen power is 0.65
//

public class Outtake extends Subsystem {

    private final DcMotorEx outtakeMotor;
    private double highVel = 1600; //TICKS PER SECOND
    private double lowVel = 900;
    private double curTargetVel = highVel;
    public double curVel;
    double[] stepSizes = {10, 1, 0.1, 0.01, 0.001};
    int stepIndex = 1;
    double F = 0;
    double P = 0;
    public Outtake(RobotContext ctx){
        super(ctx);
        outtakeMotor = ctx.hardwareMap.get(DcMotorEx.class, "outtake");
//        outtakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
//        outtakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
//        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
//        outtakeMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
    }
    public void run(){
        if(gamepad1.yWasPressed()) {
            if(curTargetVel == highVel) {
                curTargetVel = lowVel;
            } else {
                curTargetVel = highVel;
            }
        }
        if(gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }
        if(gamepad1.dpadRightWasPressed()){
            F += stepSizes[stepIndex];
        }
        if(gamepad1.dpadLeftWasPressed()){
            F -= stepSizes[stepIndex];
        }
        if(gamepad1.dpadUpWasPressed()){
            P += stepSizes[stepIndex];
        }
        if(gamepad1.dpadDownWasPressed()){
            P -= stepSizes[stepIndex];
        }

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        outtakeMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);

        outtakeMotor.setPower(curTargetVel);

        double curVel = outtakeMotor.getVelocity();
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
        return Math.abs(-outtakeMotor.getVelocity() - targetVelocity) < 30; // ticks/s tolerance
    }
}
