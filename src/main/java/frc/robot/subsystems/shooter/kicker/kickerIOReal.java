package frc.robot.subsystems.Shooter.kicker;

import frc.util.MarinersController.MarinersController.ControlMode;
import frc.util.MarinersController.MarinersSparkBase;

public class kickerIOReal implements kickerIO {
    private final MarinersSparkBase leadMotor;
    private final MarinersSparkBase followMotor;
    public kickerIOReal() {
        leadMotor = new MarinersSparkBase("Kicker/Back Motor", kickerConstants.CONTROLLER_LOCATION, kickerConstants.LEAD_MOTOR_ID, true, kickerConstants.MOTOR_TYPE);
        leadMotor.setMotorInverted(kickerConstants.LEAD_MOTOR_IS_INVERTED);
        leadMotor.setMotorIdleMode(false);
        leadMotor.setCurrentLimits(kickerConstants.LEAD_MOTOR_CURRENT_LIMIT, kickerConstants.LEAD_MOTOR_CURRENT_THRESHOLD);
        leadMotor.setPIDF(kickerConstants.PIDFGains);
        followMotor = new MarinersSparkBase("Kicker/Front Motor", kickerConstants.CONTROLLER_LOCATION, kickerConstants.FOLLOW_MOTOR_ID, true, kickerConstants.MOTOR_TYPE);
        followMotor.setMotorIdleMode(false);
        followMotor.setCurrentLimits(kickerConstants.LEAD_MOTOR_CURRENT_LIMIT, kickerConstants.LEAD_MOTOR_CURRENT_THRESHOLD);
        followMotor.setMotorAsFollower(leadMotor, kickerConstants.FOLLOW_MOTOR_INVERTED_FROM_LEAD);
        followMotor.setPIDF(kickerConstants.PIDFGains);

    }

    @Override
    public void setRPS(double setpointRps, double ffVolts) {
        leadMotor.setReference(setpointRps, ControlMode.Velocity, ffVolts);
    }

    @Override
    public void setDutyCycle(double dutyCycle) {
        leadMotor.setDutyCycle(dutyCycle);
    }

    @Override
    public void update(kickerIOInputs inputs) {
        inputs.currentRPM = leadMotor.getVelocity() * 60;
    }
    public void setVolatge(double voltage) {
        leadMotor.setVoltage(voltage);
    }
}
