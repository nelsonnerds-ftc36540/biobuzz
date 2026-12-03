package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Disabled
@TeleOp
public class outtakeTest extends OpMode {

    DcMotorEx outtake;
    double power = 0.1;

    @Override
    public void init() {
        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        outtake.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    @Override
    public void start() {
        outtake.setPower(power);
    }

    @Override
    public void loop() {
        telemetry.addData("Power", power);
        telemetry.addData("Velocity", outtake.getVelocity());
        if (gamepad1.dpadRightWasPressed() && power < 1) {
            power += 0.1;
            outtake.setPower(power);
        }
        if (gamepad1.dpadLeftWasPressed() && power > 0) {
            power -= 0.1;
            outtake.setPower(power);
        }
        if (gamepad1.a) {
            power = 0;
        }
    }
}
