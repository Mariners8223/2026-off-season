package frc.robot.subsystems.Shooter.flywheel;

import org.littletonrobotics.junction.AutoLog;

/** Hardware layer of the flywheel (lead motor plus a follower). */
public interface FlywheelIO {
    /** Logged under "Shooter/Flywheel". */
    @AutoLog
    class FlywheelInputs {
        double currentRPM;
        /** Never set (always logs 0). */
        double distanceToHub;
        /** Lead motor stator current (amps, absolute value). */
        double current;
    }

    /**
     * Runs the flywheel in closed-loop velocity.
     *
     * @param setpointRps the target speed (rotations per second)
     * @param ffVolts     the feedforward to add (volts)
     */
    void setRPS(double setpointRps, double ffVolts);

    /**
     * Reads the sensors.
     *
     * @param inputs the inputs to fill
     */
    void update(FlywheelInputs inputs);

    /**
     * Runs the flywheel open loop.
     *
     * @param volts the output (volts)
     */
    void setVoltage(double volts);
}
