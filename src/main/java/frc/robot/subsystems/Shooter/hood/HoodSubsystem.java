package frc.robot.subsystems.Shooter.hood;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Shooter.flywheel.FlywheelConstants;

/**
 * The shooter hood (sets the shot angle). Positions are in hood rotations, 0 = closed. It must be homed
 * ({@link frc.robot.commands.Shooter.HomeHood}) once after boot so 0 really is closed.
 * <p>
 * With a closed target, once the hood has settled on its hard stop the motor is stopped (it brakes) instead of the
 * PID pushing into the stop; see {@link HoodConstants#CLOSED_REST_BAND_HOOD_ROTATIONS}.
 */
public class HoodSubsystem extends SubsystemBase {
    private final HoodIO io;
    private final HoodIOInputsAutoLogged inputs = new HoodIOInputsAutoLogged();

    /** The last requested position (hood rotations), used by {@link #atAngle()}. */
    private double targetPosition = 0;
    private boolean isHomed = false;

    /** True after {@link #open} / {@link #openToPercent} until open-loop control or disable. */
    private boolean inPositionControl = false;

    /** True while the target is closed and the motor is stopped because the hood is already resting closed. */
    private boolean restingClosed = false;

    /** Where the hood was when it started resting (hood rotations). */
    private double restPosition = 0;

    private final Debouncer closedSettledDebouncer =
            new Debouncer(HoodConstants.CLOSED_REST_SETTLE_SECONDS, DebounceType.kRising);

    /** Creates the hood with the real hardware and treats the boot position as closed. */
    public HoodSubsystem() {
        this(new HoodIOReal());
    }

    /**
     * Creates the hood with a given hardware layer (the tests pass a fake one) and treats the boot position as closed.
     *
     * @param io the hardware layer
     */
    HoodSubsystem(HoodIO io) {
        this.io = io;
        resetAngleEncoder();
    }

    /** Sets the current position as 0 (closed) and the target to 0. */
    public void resetAngleEncoder() {
        io.resetAngleEncoder();
        targetPosition = 0;
    }

    /**
     * Checks whether the hood was homed since boot.
     *
     * @return true after a successful {@link frc.robot.commands.Shooter.HomeHood}
     */
    public boolean isHomed() {
        return isHomed;
    }

    /**
     * Marks the hood as homed or not.
     *
     * @param homed true once the encoder was zeroed at the hard stop
     */
    public void setHomed(boolean homed) {
        isHomed = homed;
    }

    /**
     * Runs the hood open loop (used for homing).
     *
     * @param dutyCycle the output, -1 to 1
     */
    public void setDutyCycle(double dutyCycle) {
        inPositionControl = false;
        restingClosed = false;
        io.setDutyCycle(dutyCycle);
    }

    /**
     * Turns the soft limits on or off.
     *
     * @param enabled true to limit the hood between closed and fully open
     */
    public void setSoftLimitsEnabled(boolean enabled) {
        io.setSoftLimitsEnabled(enabled);
    }

    /**
     * Gets the hood motor current (used to find the hard stop while homing).
     *
     * @return the stator current (amps)
     */
    public double getStatorCurrent() {
        return inputs.hoodStatorCurrent;
    }

    /**
     * Opens the hood to the angle from the shot table for this distance.
     *
     * @param distanceToHub distance from the robot to the hub (meters)
     */
    public void open(double distanceToHub) {
        moveTo(HoodConstants.MAX_OPEN_HOOD_ROTATIONS * FlywheelConstants.getHoodPercent(distanceToHub));
    }

    /**
     * Opens the hood to a fraction of its travel.
     *
     * @param percent 0 (closed) to 1 (fully open); clamped to that range
     */
    public void openToPercent(double percent) {
        moveTo(HoodConstants.MAX_OPEN_HOOD_ROTATIONS * MathUtil.clamp(percent, 0, 1));
    }

    /**
     * Sets the target and sends it to the position PID. While the hood is resting closed and the target is still
     * closed, nothing is sent, so the motor stays off (commands call this every loop).
     *
     * @param position the target (hood rotations, 0 = closed)
     */
    private void moveTo(double position) {
        targetPosition = position;
        inPositionControl = true;
        if (restingClosed && isTargetClosed()) {
            return;
        }
        restingClosed = false;
        io.openToPosition(targetPosition);
    }

    /**
     * Checks whether the target is the closed position.
     *
     * @return true if the target is 0 (or below)
     */
    private boolean isTargetClosed() {
        return targetPosition <= 0;
    }

    /**
     * With a closed target: stops the motor once the hood has settled near closed, and goes back to the position PID
     * if the hood is then pushed more than {@link HoodConstants#AT_ANGLE_TOLERANCE_HOOD_ROTATIONS} open. Does nothing
     * while disabled (the motor library stops the motor then) except forget the state, so after enable the hood waits
     * for a command, as before. Call once per loop, after the inputs are read.
     */
    private void updateClosedRest() {
        if (DriverStation.isDisabled()) {
            inPositionControl = false;
            restingClosed = false;
            closedSettledDebouncer.calculate(false);
            return;
        }

        boolean settledClosed = closedSettledDebouncer.calculate(inPositionControl && isTargetClosed()
                && inputs.hoodOpen < HoodConstants.CLOSED_REST_BAND_HOOD_ROTATIONS
                && Math.abs(inputs.hoodVelocity) < HoodConstants.CLOSED_REST_MAX_VELOCITY);

        if (!restingClosed && settledClosed) {
            restingClosed = true;
            restPosition = inputs.hoodOpen;
            io.stop();
        } else if (restingClosed
                && inputs.hoodOpen > restPosition + HoodConstants.AT_ANGLE_TOLERANCE_HOOD_ROTATIONS) {
            restingClosed = false;
            // Restart the settle time, so the PID gets to pull the hood back before it can rest again.
            closedSettledDebouncer.calculate(false);
            io.openToPosition(targetPosition);
        }
    }

    /** Closes the hood. */
    public void close() {
        openToPercent(0);
    }

    /**
     * Checks whether the hood reached its target.
     *
     * @return true within {@link HoodConstants#AT_ANGLE_TOLERANCE_HOOD_ROTATIONS} of the target
     */
    public boolean atAngle() {
        return Math.abs(inputs.hoodOpen - targetPosition) < HoodConstants.AT_ANGLE_TOLERANCE_HOOD_ROTATIONS;
    }

    /** Reads and logs the inputs, lets a closed hood rest, and logs the target position and the homed flag. */
    @Override
    public void periodic() {
        io.update(inputs);
        Logger.processInputs("Shooter/Hood", inputs);
        updateClosedRest();
        Logger.recordOutput("Shooter/Hood/TargetPosition", targetPosition);
        Logger.recordOutput("Shooter/Hood/IsHomed", isHomed);
        Logger.recordOutput("Shooter/Hood/RestingClosed", restingClosed);
    }
}
