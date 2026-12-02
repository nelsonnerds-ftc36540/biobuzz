package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;
public class ShootController {

    Driver driver;
    Outtake outtake;
    LimelightController limelight;
    Telemetry telemetry;
    Transfer transfer;
    Intake intake;
    Gamepad gamepad1;

    enum ShootState {
        INACTIVE,
        LOCKING,
        FEED_BALLS,
        COOL_DOWN,
    }

    ShootState state = ShootState.INACTIVE;

    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime shotTimer = new ElapsedTime();
    private boolean feeding = false;
    private static final double pivotSettleTime = 0.3;
    private static final double transferTime = 3;
    public int shotNum = 0;
    private boolean isNectar;

    private boolean pathStarted = false;
    private boolean movingForNectar = false;

    private Constants.Quadrant quadrant = null;
    public ShootController(Telemetry telemetry, Driver driver, Outtake outtake, LimelightController limelight, Transfer transfer, Intake intake, Gamepad gamepad1) {
        this.driver = driver;
        this.outtake = outtake;
        this.limelight = limelight;
        this.telemetry = telemetry;
        this.transfer = transfer;
        this.intake = intake;
        this.gamepad1 = gamepad1;
    }

    public void startShootSequence(boolean nectar){
        isNectar = nectar;
        quadrant = driver.getAllianceQuadrant();
        pathStarted = false;
        limelight.lookAtHive();
        setState(ShootState.LOCKING);
    }

    public void abort() {
        transfer.stop();
        intake.stop();
        feeding = false;
        setState(ShootState.INACTIVE);
    }

    public void update() {
        telemetry.addData("Current ShootController State", state);

        switch (state) {
            case INACTIVE:
                break;
            case LOCKING:
                driver.drive(true);
                if (gamepad1.aWasReleased()) {
                    setState(ShootState.FEED_BALLS);
                }
                break;
            case FEED_BALLS:
                driver.drive(true);

                // TODO: scale targetVelocity based on distance from hive AND maybe which ball
                double targetVelocity = isNectar ?  outtake.nectarVel : outtake.pollenVel;
                outtake.spinUp(targetVelocity);
                if (outtake.isSpunUp(targetVelocity)) {
                    transfer.start();
                    intake.start();
                    if (!feeding) {
                        feeding = true;
                        shotTimer.reset();
                    }
                    if(shotTimer.seconds() > transferTime) {
                        transfer.stop();
                        intake.stop();
                        feeding = false;
                        setState(ShootState.INACTIVE);
                        break;
                    }
                }
                break;
            default:
                break;
        }
    }

    private void setState(ShootState newState) {
        stateTimer.reset();
        state = newState;
    }

}
