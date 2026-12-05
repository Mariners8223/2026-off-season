package frc.robot.subsystems.Intake.rackAndPinion;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;

/**
 * One wiggle of the intake while intaking: to {@link RackAndPinionConstants#INTAKE_WIGGLE_FRACTION} of open, wait
 * {@link RackAndPinionConstants#INTAKE_WIGGLE_HOLD_SECONDS}, fully open, wait again, then end. Use it with
 * {@code .repeatedly()} to keep wiggling. If it's stopped partway, the intake is sent fully open.
 */
public class SlightlyOpenAndCloseIntake extends Command {
    private final RackAndPinionSubsystem rackAndPinion;
    private final Timer timer = new Timer();

    /** Whether the second move (fully open) was sent in this wiggle. */
    private boolean sentOpen;

    /**
     * Creates the command.
     *
     * @param rackAndPinion the intake rack-and-pinion
     */
    public SlightlyOpenAndCloseIntake(RackAndPinionSubsystem rackAndPinion) {
        this.rackAndPinion = rackAndPinion;
        addRequirements(rackAndPinion);
    }

    /** Sends the intake part way in (to the wiggle fraction of open) and starts the timer. */
    @Override
    public void initialize() {
        rackAndPinion.extendTo(rackAndPinion.getOpenPosition() * RackAndPinionConstants.INTAKE_WIGGLE_FRACTION);
        sentOpen = false;
        timer.restart();
    }

    /** After the first hold time, sends the intake fully open. */
    @Override
    public void execute() {
        if (!sentOpen && timer.hasElapsed(RackAndPinionConstants.INTAKE_WIGGLE_HOLD_SECONDS)) {
            rackAndPinion.extend();
            sentOpen = true;
        }
    }

    /**
     * Checks whether the wiggle is done.
     *
     * @return true after both hold times
     */
    @Override
    public boolean isFinished() {
        return timer.hasElapsed(2 * RackAndPinionConstants.INTAKE_WIGGLE_HOLD_SECONDS);
    }

    /**
     * When stopped partway (e.g. L1 released), sends the intake fully open, where intaking leaves it.
     *
     * @param interrupted true if the command was stopped before the wiggle finished
     */
    @Override
    public void end(boolean interrupted) {
        if (interrupted && !sentOpen) {
            rackAndPinion.extend();
        }
    }
}
