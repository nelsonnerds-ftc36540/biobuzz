package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp
public class test2 extends OpMode {

    DcMotor intake;
    DcMotor outtake;
    Servo scoopy;

    @Override
    public void init() {
        intake = hardwareMap.get(DcMotor.class, "intake");
        outtake = hardwareMap.get(DcMotor.class, "outtake");
        scoopy = hardwareMap.get(Servo.class, "scoopy");
    }

    @Override
    public void loop() {
        if(gamepad1.a) {
            intake.setPower(-0.7);
        } else {
            intake.setPower(0);
        }
        if(gamepad1.b) {
            outtake.setPower(-1);
        } else {
            outtake.setPower(0);
        }
        if(gamepad1.dpad_up) {

        }
    }
}
