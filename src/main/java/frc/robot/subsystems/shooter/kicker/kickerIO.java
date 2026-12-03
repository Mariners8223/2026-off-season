package frc.robot.subsystems.Shooter.kicker;

import org.littletonrobotics.junction.AutoLog;

public interface kickerIO {
    @AutoLog
    public class kickerIOInputs {

        double currentRPM;
    }
    void setRPS(double setpointRps, double ffVolts);
    void setDutyCycle(double dutyCycle);
    void update(kickerIOInputs inputs);
    void setVolatge(double voltage);
}
