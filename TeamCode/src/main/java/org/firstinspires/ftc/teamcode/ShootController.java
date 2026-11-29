package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;
public class ShootController {

    Driver driver;
    Outtake outtake;
    LimelightController limelight;
    Telemetry telemetry;
    Transfer transfer;
    Intake intake;

    enum ShootState {
        INACTIVE,
        SEARCHING,
        ALIGNING,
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
    public ShootController(Telemetry telemetry, Driver driver, Outtake outtake, LimelightController limelight, Transfer transfer, Intake intake) {
        this.driver = driver;
        this.outtake = outtake;
        this.limelight = limelight;
        this.telemetry = telemetry;
        this.transfer = transfer;
        this.intake = intake;
    }

    public void startShootSequence(boolean nectar){
        isNectar = nectar;
        quadrant = driver.getAllianceQuadrant();
        pathStarted = false;
        limelight.lookAtHive();
        setState(ShootState.ALIGNING);
    }

    public void update() {
        telemetry.addData("Current ShootController State", state);

        switch (state) {
            case INACTIVE:
                break;
            case SEARCHING:
                if (stateTimer.seconds() >= pivotSettleTime) {
                    telemetry.addData("quadrant", quadrant);
                    if (limelight.hasTarget(quadrant)) {
                        setState(ShootState.FEED_BALLS);
                    }
                }
                driver.drive();
                break;
            case ALIGNING:
                if (!pathStarted) {
                    driver.toNearestShootPos();
                    pathStarted = true;
                }
                driver.update(); // follower.update() + telemetry
                if (!driver.getFollower().following()) {
                    if (!movingForNectar && isNectar) {
                        driver.driveRelative(new RelativePose(0, 17.5, 0));
                        movingForNectar = true;
                    } else {
                        setState(ShootState.SEARCHING);
                        movingForNectar = false;
                        pathStarted = false;
                    }
                }
                break;
            case FEED_BALLS:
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
