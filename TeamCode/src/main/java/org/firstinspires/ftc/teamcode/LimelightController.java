package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

public class LimelightController extends Subsystem {
    public final Servo llPivot;
    public double ballDetectionAngle = 0;
    public double hiveDetectionAngle = 0.6;
    public boolean pivotDown = false;

    private final Limelight3A limelight;

    private enum Quadrant {
        BLUE_AUDIENCE,
        BLUE_SCORING,
        RED_AUDIENCE,
        RED_SCORING
    }

    public LimelightController(RobotContext ctx){
        super(ctx);
        llPivot = hardwareMap.get(Servo.class, "llPivot");
        lookAtHive();
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0); // Replace 0 with your AprilTag pipeline index
        limelight.start();
    }
    public void lookAtHive(){
        llPivot.setPosition(hiveDetectionAngle);
    }

    public void lookAtFloor() {
        llPivot.setPosition(ballDetectionAngle);
    }

    public Boolean isLookingAtHive() {
        return llPivot.getPosition() == hiveDetectionAngle;
    }

    private static final Set<Integer> BLUE_SCORING = new HashSet<>(Arrays.asList(42, 43, 44, 45));

    public boolean hasTarget() {
        LLResult result = limelight.getLatestResult();
        if (result == null) {
            telemetry.addLine("result is null (not started / not connected)");
            return false;
        }

        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();

        List<Integer> fiducialIds = new ArrayList<>();
        for (LLResultTypes.FiducialResult f : fiducials) {
            fiducialIds.add(f.getFiducialId());
        }
        telemetry.addData("Fiducial IDs", fiducialIds);

        boolean seesGoal = false;
        for (int id : fiducialIds) {
            if (BLUE_SCORING.contains(id)) {
                seesGoal = true;
                break;
            }
        }
        telemetry.addData("sees goal", seesGoal);

        return seesGoal;
    }



//    public void run(){
//        if (gamepad1.leftTriggerWasPressed()) {
//            if (pivotDown) {
//                lookAtHive();
//                pivotDown = false;
//            } else {
//                lookAtFloor();
//                pivotDown = true;
//            }
//        }
//    }
    public void run() {
        if (gamepad1.xWasPressed()) {
            llPivot.setPosition(llPivot.getPosition() - 0.05);
        } else if (gamepad1.bWasPressed()) {
            llPivot.setPosition(llPivot.getPosition() + 0.05);
        }
    }
}