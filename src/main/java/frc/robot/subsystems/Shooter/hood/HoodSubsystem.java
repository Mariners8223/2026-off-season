package frc.robot.subsystems.Shooter.hood;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Shooter.flywheel.FlywheelConstants;

/**
 * The shooter hood (sets the shot angle). Positions are in hood rotations, 0 = closed. It must be homed
 * ({@link frc.robot.commands.Shooter.HomeHood}) once after boot so 0 really is closed.
 */
public class HoodSubsystem extends SubsystemBase {
    private final HoodIO io;
    private final HoodIOInputsAutoLogged inputs = new HoodIOInputsAutoLogged();

    /** The last requested position (hood rotations), used by {@link #atAngle()}. */
    private double targetPosition = 0;
    private boolean isHomed = false;

    /** Creates the hood with the real hardware and treats the boot position as closed. */
    public HoodSubsystem() {
        io = new HoodIOReal();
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
     * Opens the hood to the angle from the shot table for this distance, or closes it.
     * The target used by {@link #atAngle()} is always set from the distance, even when closing.
     *
     * @param distanceToHub distance from the robot to the hub (meters)
     * @param shouldClose   true to close the hood instead of opening it
     */
    public void open(double distanceToHub, boolean shouldClose) {
        targetPosition = HoodConstants.MAX_OPEN_HOOD_ROTATIONS * FlywheelConstants.getHoodPercent(distanceToHub);
        if (shouldClose) {
            io.openToPosition(0);
        } else {
            io.openToPosition(targetPosition);
        }
    }

    /**
     * Opens the hood to a fraction of its travel.
     *
     * @param percent 0 (closed) to 1 (fully open); clamped to that range
     */
    public void openToPercent(double percent) {
        targetPosition = HoodConstants.MAX_OPEN_HOOD_ROTATIONS * MathUtil.clamp(percent, 0, 1);
        io.openToPosition(targetPosition);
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

    /** Reads and logs the inputs, the target position and the homed flag. */
    @Override
    public void periodic() {
        io.update(inputs);
        Logger.processInputs("Shooter/Hood", inputs);
        Logger.recordOutput("Shooter/Hood/TargetPosition", targetPosition);
        Logger.recordOutput("Shooter/Hood/IsHomed", isHomed);
    }
}
