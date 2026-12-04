package frc.robot.subsystems.Shooter.kicker;

import org.littletonrobotics.junction.AutoLog;

/** Hardware layer of the kicker (pushes the balls into the flywheel). */
public interface KickerIO {
    /** Logged under "Shooter/Kicker". */
    @AutoLog
    class KickerIOInputs {
        double currentRPM;
    }

    /**
     * Runs the kicker in closed-loop velocity.
     *
     * @param setpointRps the target speed (rotations per second)
     * @param ffVolts     the feedforward to add (volts)
     */
    void setRPS(double setpointRps, double ffVolts);

    /**
     * Runs the kicker open loop.
     *
     * @param dutyCycle the output, -1 to 1
     */
    void setDutyCycle(double dutyCycle);

    /**
     * Reads the sensors.
     *
     * @param inputs the inputs to fill
     */
    void update(KickerIOInputs inputs);
}
