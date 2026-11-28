package frc.robot.subsystems.Shooter.hood;

import org.littletonrobotics.junction.AutoLog;

public interface hoodIO {
    @AutoLog
    public class hoodIOInputs {
        double hoodOpen;
        double hoodVelocity;
        double hoodStatorCurrent;
    }
    void setSoftLimitsEnabled(boolean enabled);
    void resetAngleEncoder();
    void openToPosition(double openPosition);
    void update(hoodIOInputs inputs);
    void setVoltage(double volts);
    void setDutyCycle(double dutyCycle);
}