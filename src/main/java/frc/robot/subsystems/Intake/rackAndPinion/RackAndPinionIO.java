package frc.robot.subsystems.Intake.rackAndPinion;

import org.littletonrobotics.junction.AutoLog;

/** Hardware layer of the intake rack-and-pinion. Positions are motor rotations (0 = in, negative = out). */
public interface RackAndPinionIO {
    /** Logged under "Intake/RackAndPinion". */
    @AutoLog
    class RackAndPinionInputs {
        /** Position (rotations). */
        double PinionRotation;
        /** Stator current (amps, absolute value). */
        double current;
        /** The current has been high for the stall debounce time. */
        boolean currentStalled;
        /** The position has barely changed for the stall debounce time. */
        boolean enchoderStalled;
    }

    /** Sets the current position as 0. */
    void resetAngleEncoder();

    /**
     * Moves to a position along the motion profile.
     *
     * @param position the target (rotations)
     */
    void extendTo(double position);

    /**
     * Reads the sensors and updates the stall checks.
     *
     * @param inputs the inputs to fill
     */
    void update(RackAndPinionInputs inputs);

    /** Stops the motor. */
    void stop();
}
