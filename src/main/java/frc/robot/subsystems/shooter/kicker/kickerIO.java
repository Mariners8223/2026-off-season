package frc.robot.subsystems.Shooter.kicker;

import org.littletonrobotics.junction.AutoLog;

public interface kickerIO {
    @AutoLog
    public class kickerIOInputs {

        double currentRPM;
    }
    void setDutyCycle(double DutyCycle);
    void update(kickerIOInputs inputs);
    void setVolatge(double voltage);
}
