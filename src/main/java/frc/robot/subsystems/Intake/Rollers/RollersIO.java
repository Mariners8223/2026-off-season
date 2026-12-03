package frc.robot.subsystems.Intake.Rollers;

import org.littletonrobotics.junction.AutoLog;

/** Add your docs here. */
public interface RollersIO {
    @AutoLog
    class RollersInputs {
        double firstCurrentAmps;
        double secondCurrentAmps;
        double firstVelocityRps;
        double secondVelocityRps;
    }
    void update(RollersInputs inputs);
    void setDutyCycle(double dutyCycle);
    void setFirstDutyCycle(double dutyCycle);
    void setSecondDutyCycle(double dutyCycle);
}