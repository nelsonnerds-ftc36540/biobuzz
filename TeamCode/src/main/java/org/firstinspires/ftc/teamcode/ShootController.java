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
    Gamepad gamepad1;

    enum ShootState {
        INACTIVE,
        LOCKING,
        FEED_BALLS,
    }

    ShootState state = ShootState.INACTIVE;

    private final ElapsedTime stateTimer = new ElapsedTime();
    private static final double transferTime = 3;
    private boolean isNectar;

    // True once the driver has pressed the feed button during LOCKING; the feed starts as soon
    // as the flywheel is at speed (so an early press isn't lost).
    private boolean feedQueued = false;

    public ShootController(Telemetry telemetry, Driver driver, Outtake outtake, LimelightController limelight, Transfer transfer, Gamepad gamepad1) {
        this.driver = driver;
        this.outtake = outtake;
        this.limelight = limelight;
        this.telemetry = telemetry;
        this.transfer = transfer;
        this.gamepad1 = gamepad1;
    }

    // Enter LOCKING: auto-aim + flywheel on. Intake is controlled separately (left trigger).
    public void startShootSequence(boolean nectar){
        isNectar = nectar;
        feedQueued = false;
        // wasPressed() latches presses made while nobody was polling it (i.e. during DRIVE).
        // Discard any of those so they can't trigger a feed the instant we enter LOCKING.
        gamepad1.aWasPressed();
        limelight.lookAtHive();
        setState(ShootState.LOCKING);
    }

    // Exit from any state: stop transfer and let the flywheel coast down.
    public void abort() {
        transfer.stop();
        outtake.halt();
        feedQueued = false;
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

                // Cross (PS4 "X"): feed. Pressing before the flywheel is at speed queues the feed.
                // Use gamepad1.xWasPressed() for Square instead.
                if (gamepad1.aWasPressed()) {
                    feedQueued = true;
                }
                if (feedQueued && outtake.isSpunUp(targetVelocity)) {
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
