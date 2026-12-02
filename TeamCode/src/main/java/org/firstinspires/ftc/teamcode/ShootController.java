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

    // Enter LOCKING: auto-aim + flywheel on. Intake is controlled separately (left trigger).
    public void startShootSequence(boolean nectar){
        isNectar = nectar;
        quadrant = driver.getAllianceQuadrant();
        pathStarted = false;
        limelight.lookAtHive();
        setState(ShootState.LOCKING);
    }

    // Exit from any state: stop transfer and flywheel.
    public void abort() {
        transfer.stop();
        outtake.spinUp(0);
        setState(ShootState.INACTIVE);
        UberNerdTele.state = UberNerdTele.State.DRIVE;
    }

    public void update() {
        telemetry.addData("Current ShootController State", state);

        switch (state) {
            case INACTIVE:
                break;

            case LOCKING: {
                driver.drive(true);

                // TODO: scale targetVelocity based on distance from hive AND maybe which ball
                double targetVelocity = isNectar ? outtake.nectarVel : outtake.pollenVel;
                outtake.spinUp(targetVelocity);

                boolean ready = outtake.isSpunUp(targetVelocity);
                telemetry.addData("Flywheel Ready", ready);

                // Cross (PS4 "X"): feed, only once the flywheel is at speed.
                // Use gamepad1.xWasPressed() for Square instead.
                boolean feedPressed = gamepad1.aWasPressed();
                if (feedPressed && ready) {
                    setState(ShootState.FEED_BALLS);
                }
                break;
            }

            case FEED_BALLS:
                driver.drive(true);

                // Transfer only. Flywheel keeps spinning at the speed set in LOCKING.
                transfer.start();
                if (stateTimer.seconds() > transferTime) {
                    abort();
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