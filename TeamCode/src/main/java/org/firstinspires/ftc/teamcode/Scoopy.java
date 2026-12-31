package org.firstinspires.ftc.teamcode;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.Servo;

public class Scoopy extends Subsystem {
    private final Servo scoopyServo;
    private final double scoopyUpPos = 0.975;
    private final double scoopyDownPos = 0.3;
    private boolean scoopyDown = false;
    private double tempVar = 0.5;
    public Scoopy(RobotContext ctx){
        super(ctx);
        scoopyServo = hardwareMap.get(Servo.class, "scoopy");
        scoopyServo.setPosition(scoopyUpPos);
    }
    public void moveUp(){
        scoopyServo.setPosition(scoopyUpPos);
    }
    public void moveDown(){
        scoopyServo.setPosition(scoopyDownPos);
    }
    public void run(){
//         Left bumper: toggle up/down
        if (gamepad1.leftBumperWasPressed()) {
            if (scoopyDown) {
                moveUp();
                scoopyDown = false;
            } else {
                moveDown();
                scoopyDown = true;
            }
        }
        telemetry.addData("Scoopy Position", scoopyDown ? "Down" : "Up");
    }
//    public void run() {
//        boolean changed = false;
//        if (gamepad1.dpadUpWasPressed()) {
//            tempVar += 0.05;
//            changed = true;
//        }
//        if (gamepad1.dpadDownWasPressed()) {
//            tempVar -= 0.05;
//            changed = true;
//        }
//        if (changed) {
//            scoopyServo.setPosition(tempVar);
//        }
//        telemetry.addData("Position", tempVar);
//    }
    public Command raiseScoopy() {
        return Command.build()
                .setExecute(this::moveUp)
                .setDone(() -> Math.abs(scoopyServo.getPosition() - scoopyUpPos) < 0.01)
                .requiring(scoopyServo);
    }
    public Command lowerScoopy() {
        return Command.build()
                .setExecute(this::moveDown)
                .setDone(() -> Math.abs(scoopyServo.getPosition() - scoopyDownPos) < 0.01)
                .requiring(scoopyServo);
    }

}