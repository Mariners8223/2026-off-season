package frc.robot.subsystems.Intake.Rollers;

import org.littletonrobotics.junction.AutoLog;

/** Hardware layer of the intake rollers. */
public interface RollersIO {
    /** Logged under "Intake/Rollers". Velocities are roller rotations per second (after the gear ratio). */
    @AutoLog
    class RollersInputs {
        double firstCurrentAmps;
        double secondCurrentAmps;
        double firstVelocityRps;
        double secondVelocityRps;
    }

    /**
     * Reads the sensors.
     *
     * @param inputs the inputs to fill
     */
    void update(RollersInputs inputs);

    /**
     * Runs both rollers open loop.
     *
     * @param dutyCycle the output, -1 to 1 (positive = intake)
     */
    void setDutyCycle(double dutyCycle);
}
