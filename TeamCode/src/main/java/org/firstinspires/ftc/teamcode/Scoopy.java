package org.firstinspires.ftc.teamcode;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.Servo;

public class Scoopy extends Subsystem {
    private final Servo scoopyServo;
    private final double scoopyUpPos = 0.950;
    private final double scoopyDownPos = 0.509;
    private boolean scoopyDown = false;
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

        // CALIBRATION
        if (gamepad1.dpadUpWasPressed()) {
            scoopyServo.setPosition(scoopyServo.getPosition()+.05);
        }
        if (gamepad1.dpadDownWasPressed()) {
            scoopyServo.setPosition(scoopyServo.getPosition()-.05);
        }

        telemetry.addData("position", scoopyServo.getPosition());
        if (gamepad1.rightTriggerWasPressed()) {
            if (scoopyDown) {
                moveUp();
                scoopyDown = false;
            } else {
                moveDown();
                scoopyDown = true;
            }
        }
        telemetry.addData("Servo Position", scoopyServo.getPosition());
        telemetry.addData("Scoopy Position", scoopyDown ? "Down" : "Up");
    }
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
