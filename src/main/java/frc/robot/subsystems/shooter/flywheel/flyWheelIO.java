package frc.robot.subsystems.Shooter.flywheel;

import org.littletonrobotics.junction.AutoLog;

public interface flyWheelIO {
    @AutoLog
    class flyWheelInputs {
        double currentRPM;
        double distanceToHub;
        double current;
    }
    void setRPS(double setpointRps, double ffVolts);
    void update(flyWheelInputs inputs);
    void setVoltage(double volts);
    void setDutyCycle(double dutyCycle);
}
