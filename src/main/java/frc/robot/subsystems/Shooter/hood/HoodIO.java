package frc.robot.subsystems.Shooter.hood;

import org.littletonrobotics.junction.AutoLog;

/** Hardware layer of the hood. Positions are in hood rotations (0 = closed). */
public interface HoodIO {
    /** Logged under "Shooter/Hood". */
    @AutoLog
    class HoodIOInputs {
        /** Hood position (hood rotations, 0 = closed). */
        double hoodOpen;
        double hoodVelocity;
        double hoodStatorCurrent;
    }

    /**
     * Turns the soft limits (RIO and Talon) on or off. Homing turns them off to reach the hard stop.
     *
     * @param enabled true to limit the hood between closed and fully open
     */
    void setSoftLimitsEnabled(boolean enabled);

    /** Sets the current hood position as 0 (closed). */
    void resetAngleEncoder();

    /**
     * Moves the hood to a position with the position PID.
     *
     * @param openPosition the target (hood rotations, 0 = closed)
     */
    void openToPosition(double openPosition);

    /**
     * Reads the sensors.
     *
     * @param inputs the inputs to fill
     */
    void update(HoodIOInputs inputs);

    /**
     * Runs the hood open loop.
     *
     * @param dutyCycle the output, -1 to 1
     */
    void setDutyCycle(double dutyCycle);

    /** Stops the motor: no output and no position control (the motor brakes) until the next move. */
    void stop();
}
