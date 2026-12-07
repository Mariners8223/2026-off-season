package frc.robot.subsystems.Intake.rackAndPinion;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;

/**
 * One wiggle of the intake: part way in, wait, fully open, wait again, then end. Use it with {@code .repeatedly()} to
 * keep wiggling. If it's stopped partway, the intake is sent fully open.
 * <p>
 * While intaking it goes to {@link RackAndPinionConstants#INTAKE_WIGGLE_FRACTION} of open and waits
 * {@link RackAndPinionConstants#INTAKE_WIGGLE_HOLD_SECONDS}; the agitating (RobotContainer.agitateIntake) uses its own
 * position and wait.
 */
public class SlightlyOpenAndCloseIntake extends Command {
    private final RackAndPinionSubsystem rackAndPinion;
    private final DoubleSupplier pulledInPosition;
    private final double holdSeconds;
    private final Timer timer = new Timer();

    /** Whether the second move (fully open) was sent in this wiggle. */
    private boolean sentOpen;

    /**
     * Creates the intaking wiggle: between {@link RackAndPinionConstants#INTAKE_WIGGLE_FRACTION} of open and fully
     * open, {@link RackAndPinionConstants#INTAKE_WIGGLE_HOLD_SECONDS} each.
     *
     * @param rackAndPinion the intake rack-and-pinion
     */
    public SlightlyOpenAndCloseIntake(RackAndPinionSubsystem rackAndPinion) {
        this(rackAndPinion,
                () -> rackAndPinion.getOpenPosition() * RackAndPinionConstants.INTAKE_WIGGLE_FRACTION,
                RackAndPinionConstants.INTAKE_WIGGLE_HOLD_SECONDS);
    }

    /**
     * Creates a wiggle between a pulled-in position and fully open.
     *
     * @param rackAndPinion    the intake rack-and-pinion
     * @param pulledInPosition where the first move goes (rotations, 0 = in, negative = out), read at the start of
     *                         each wiggle
     * @param holdSeconds      the time each of the two moves gets before the next one is sent
     */
    public SlightlyOpenAndCloseIntake(RackAndPinionSubsystem rackAndPinion, DoubleSupplier pulledInPosition,
            double holdSeconds) {
        this.rackAndPinion = rackAndPinion;
        this.pulledInPosition = pulledInPosition;
        this.holdSeconds = holdSeconds;
        addRequirements(rackAndPinion);
    }

    /** Sends the intake part way in (to the pulled-in position) and starts the timer. */
    @Override
    public void initialize() {
        rackAndPinion.extendTo(pulledInPosition.getAsDouble());
        sentOpen = false;
        timer.restart();
    }

    /** After the first hold time, sends the intake fully open. */
    @Override
    public void execute() {
        if (!sentOpen && timer.hasElapsed(holdSeconds)) {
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
        return timer.hasElapsed(2 * holdSeconds);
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
