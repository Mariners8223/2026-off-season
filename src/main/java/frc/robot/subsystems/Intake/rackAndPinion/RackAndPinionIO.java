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
     * Moves to a position along the motion profile, with a constant extra voltage added to the PID output (during
     * the move and while holding the position afterwards).
     *
     * @param position  the target (rotations)
     * @param pushVolts extra volts, positive = inward (toward 0), negative = outward; 0 for plain position control
     */
    void extendTo(double position, double pushVolts);

    /**
     * Reads the sensors and updates the stall checks.
     *
     * @param inputs the inputs to fill
     */
    void update(RackAndPinionInputs inputs);

    /** Stops the motor. */
    void stop();
}
