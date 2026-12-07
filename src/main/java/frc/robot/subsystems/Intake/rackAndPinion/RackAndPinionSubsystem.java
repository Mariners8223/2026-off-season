package frc.robot.subsystems.Intake.rackAndPinion;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Intake.rackAndPinion.RackAndPinionConstants.RackAndPinionState;
import frc.util.TunableNumber;

/**
 * Slides the intake in and out. Positions are motor rotations: 0 = in, negative = out. If the motor stalls during
 * a move it is stopped, and every move is refused until {@link #clearStall()} is called.
 */
public class RackAndPinionSubsystem extends SubsystemBase {
    private final RackAndPinionIO io;
    private final RackAndPinionInputsAutoLogged inputs = new RackAndPinionInputsAutoLogged();

    private final TunableNumber openFraction =
            new TunableNumber("Intake/Open Fraction", RackAndPinionConstants.OPEN_FRACTION);
    private final TunableNumber shootingCycleFraction =
            new TunableNumber("Intake/Shooting Cycle Fraction", RackAndPinionConstants.SHOOTING_CYCLE_FRACTION);
    private final TunableNumber agitateFraction =
            new TunableNumber("Intake/Agitate Fraction", RackAndPinionConstants.AGITATE_FRACTION);

    /** Where the intake was last sent. */
    private RackAndPinionState state = RackAndPinionState.CLOSE;
    private boolean isStalled = false;
    private boolean inPositionControl = false;
    private double lastMoveStartTime = 0;

    /** Creates the rack-and-pinion with the real hardware and treats the boot position as in (0). */
    public RackAndPinionSubsystem() {
        io = new RackAndPinionIOReal();
        resetAngleEncoder();
    }

    /**
     * Gets where the intake pulls back to while cycling during shooting.
     *
     * @return the open position times (1 - Shooting Cycle Fraction), in rotations
     */
    public double getShootingCyclePosition() {
        return getOpenPosition() * (1 - MathUtil.clamp(shootingCycleFraction.get(), 0, 1));
    }

    /**
     * Gets where the intake pulls back to while agitating (intake out, not intaking).
     *
     * @return the open position times the Agitate Fraction, in rotations
     */
    public double getAgitatePosition() {
        return getOpenPosition() * MathUtil.clamp(agitateFraction.get(), 0, 1);
    }

    /** Sets the current position as 0 (in). */
    public void resetAngleEncoder() {
        io.resetAngleEncoder();
    }

    /**
     * Opens the intake to the open position (state OPEN), pushing outward by
     * {@link RackAndPinionConstants#HOLD_OUT_VOLTS} so it stays out. Does nothing while stalled.
     */
    public void extend() {
        if (moveTo(getOpenPosition(), -RackAndPinionConstants.HOLD_OUT_VOLTS)) {
            state = RackAndPinionState.OPEN;
        }
    }

    /**
     * Moves the intake to a position (state HALF), with no extra push. Does nothing while stalled.
     *
     * @param position the target (rotations, 0 = in, negative = out)
     */
    public void extendTo(double position) {
        if (moveTo(position, 0)) {
            state = RackAndPinionState.HALF;
        }
    }

    /**
     * Pulls the intake all the way in (state CLOSE), pushing inward by {@link RackAndPinionConstants#HOLD_IN_VOLTS}
     * so it doesn't slide back out. Does nothing while stalled.
     */
    public void retract() {
        if (moveTo(0, RackAndPinionConstants.HOLD_IN_VOLTS)) {
            state = RackAndPinionState.CLOSE;
        }
    }

    /**
     * Starts a profiled move and restarts the stall grace time.
     *
     * @param position  the target (rotations)
     * @param pushVolts extra volts on top of the PID (positive = inward, negative = outward)
     * @return false (and no move) while stalled, true otherwise
     */
    private boolean moveTo(double position, double pushVolts) {
        if (isStalled) {
            return false;
        }
        inPositionControl = true;
        lastMoveStartTime = Timer.getFPGATimestamp();
        io.extendTo(position, pushVolts);
        return true;
    }

    /**
     * Gets where "open" is.
     *
     * @return the Open Fraction (or its live dashboard value) times full travel, in rotations
     */
    public double getOpenPosition() {
        return MathUtil.clamp(openFraction.get(), 0, 1) * RackAndPinionConstants.FULL_TRAVEL_ROTATIONS;
    }

    /**
     * Gets where the rack-and-pinion actually is.
     *
     * @return the position (rotations; 0 = in, FULL_TRAVEL_ROTATIONS = full travel)
     */
    public double getPosition() {
        return inputs.PinionRotation;
    }

    /**
     * Checks whether the intake is really in (by the encoder), not just whether it was last told to go in.
     *
     * @return true within {@link RackAndPinionConstants#CLOSED_TOLERANCE_ROTATIONS} of 0
     */
    public boolean isClosed() {
        return Math.abs(getPosition()) < RackAndPinionConstants.CLOSED_TOLERANCE_ROTATIONS;
    }

    /**
     * Checks whether the intake is really at the open position (by the encoder).
     *
     * @return true within {@link RackAndPinionConstants#CLOSED_TOLERANCE_ROTATIONS} of {@link #getOpenPosition()}
     */
    public boolean isOpen() {
        return Math.abs(getPosition() - getOpenPosition()) < RackAndPinionConstants.CLOSED_TOLERANCE_ROTATIONS;
    }

    /** Allows moves again after a stall. */
    public void clearStall() {
        isStalled = false;
    }

    /** Stops the motor and leaves position control. */
    private void stop() {
        inPositionControl = false;
        io.stop();
    }

    /**
     * Reads and logs the inputs, moves an open intake when the open fraction is edited, and stops the motor on a
     * stall (except right after a move starts).
     */
    @Override
    public void periodic() {
        io.update(inputs);
        Logger.processInputs("Intake/RackAndPinion", inputs);

        // Editing the open fraction live moves an open intake straight to the new spot, so it's easy to tune.
        if (openFraction.hasChanged() && inPositionControl && state == RackAndPinionState.OPEN) {
            extend();
        }

        // Ignore the current spike right after a new move starts (accelerating draws a lot of current),
        // otherwise a normal retract can count as a stall and stop halfway.
        boolean inStallGrace =
                Timer.getFPGATimestamp() - lastMoveStartTime < RackAndPinionConstants.STALL_GRACE_SECONDS;
        if (inPositionControl && !inStallGrace && inputs.currentStalled && !isStalled) {
            isStalled = true;
            stop();
        }

        Logger.recordOutput("Intake/RackAndPinion/Stalled", isStalled);
        Logger.recordOutput("Intake/RackAndPinion/Closed", isClosed());
    }

    /**
     * Gets where the intake was last sent.
     *
     * @return OPEN, HALF or CLOSE
     */
    public RackAndPinionState getState() {
        return state;
    }
}
