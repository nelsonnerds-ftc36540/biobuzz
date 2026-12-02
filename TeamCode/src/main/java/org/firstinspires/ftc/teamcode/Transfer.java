package org.firstinspires.ftc.teamcode;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.DcMotor;

public class Transfer extends Subsystem{
    private final DcMotor transfer;
    private double transferSpeed = 0.9;
    private boolean spinning = false;
    public Transfer(RobotContext ctx) {
        super(ctx);
        transfer = ctx.hardwareMap.get(DcMotor.class, "transfer");
    }
    public void start(double speed){
        transfer.setPower(speed);

    }
    public void start(){
        start(transferSpeed);
    }
    public void stop(){
        transfer.setPower(0);
    }
    public void run() {
        if (gamepad1.yWasPressed()) {
            if (spinning) {
                stop();
                spinning = false;
            } else {
                start();
                spinning = true;
            }
        }
    }

    public Command stopNow() {
        return Commands.instant(this::stop);
    }
}