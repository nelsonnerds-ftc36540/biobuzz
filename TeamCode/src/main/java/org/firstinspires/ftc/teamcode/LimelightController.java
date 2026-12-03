package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.Constants.Quadrant;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

public class LimelightController extends Subsystem {
    public final Servo llPivot;
    public double ballDetectionAngle = 0;
    public double hiveDetectionAngle = 0.6;
    public boolean pivotDown = false;

    public final Limelight3A limelight;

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

    private static final Set<Integer> BLUE_SCORING_TAGS = new HashSet<>(Arrays.asList(42, 43, 44, 45));
    private static final Set<Integer> BLUE_AUDIENCE_TAGS = new HashSet<>(Arrays.asList(38, 39, 40, 41));
    private static final Set<Integer> RED_AUDIENCE_TAGS = new HashSet<>(Arrays.asList(34, 35, 36, 37));
    private static final Set<Integer> RED_SCORING_TAGS = new HashSet<>(Arrays.asList(30, 31, 32, 33));
    Map<Constants.Quadrant, Set<Integer>> tagsByQuadrant = Map.of(
            Quadrant.BLUE_SCORING, BLUE_SCORING_TAGS,
            Quadrant.BLUE_AUDIENCE, BLUE_AUDIENCE_TAGS,
            Quadrant.RED_SCORING, RED_SCORING_TAGS,
            Quadrant.RED_AUDIENCE, RED_AUDIENCE_TAGS
    );

//    public boolean hasTarget(Constants.Quadrant quadrant) {
//        LLResult result = limelight.getLatestResult();
//        if (result == null) {
//            telemetry.addLine("result is null (not started / not connected)");
//            return false;
//        }
//
//        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
//
//        List<Integer> fiducialIds = new ArrayList<>();
//        for (LLResultTypes.FiducialResult f : fiducials) {
//            fiducialIds.add(f.getFiducialId());
//        }
//        telemetry.addData("Fiducial IDs", fiducialIds);
//        telemetry.addData("looking for", tagsByQuadrant.get(quadrant));
//
//        boolean seesGoal = false;
//        for (int id : fiducialIds) {
//            if (tagsByQuadrant.get(quadrant).contains(id)) {
//                seesGoal = true;
//                break;
//            }
//        }
//        telemetry.addData("sees goal", seesGoal);
//
//        return seesGoal;
//    }

    // Results older than this (ms) are ignored. After a lag or disconnect getLatestResult() keeps
    // returning the last frame it got, which would otherwise look like a live "target seen".
    private static final long MAX_RESULT_STALENESS_MS = 100;

    public boolean hasTarget(Constants.Quadrant quadrant) {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            telemetry.addLine("no valid limelight result");
            return false;
        }
        if (result.getStaleness() > MAX_RESULT_STALENESS_MS) {
            telemetry.addData("limelight result stale (ms)", result.getStaleness());
            return false;
        }
        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        Set<Integer> wanted = tagsByQuadrant.get(quadrant);
        if (fiducials == null || wanted == null) {
            telemetry.addData("fiducials/wanted null", quadrant);
            return false;
        }
        boolean seesGoal = false;
        List<Integer> ids = new ArrayList<>();
        for (LLResultTypes.FiducialResult f : fiducials) {
            ids.add(f.getFiducialId());
            if (wanted.contains(f.getFiducialId())) seesGoal = true;
        }
        telemetry.addData("Fiducial IDs", ids);
        telemetry.addData("looking for", wanted);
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