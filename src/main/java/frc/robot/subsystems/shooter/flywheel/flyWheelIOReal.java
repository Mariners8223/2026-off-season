package frc.robot.subsystems.Shooter.flywheel;

import frc.util.MarinersController.MarinersTalonFX;
import frc.util.MarinersController.MarinersController.ControlMode;

public class flyWheelIOReal implements flyWheelIO {
    private final MarinersTalonFX leadFlyWheel;
    private final MarinersTalonFX followFlyWheel;

    public flyWheelIOReal() {
        leadFlyWheel = new MarinersTalonFX("Shooter/Lead flywheel Motor", flyWheelConstants.CONTROLLER_LOCATION, flyWheelConstants.MOTOR_ID);
        leadFlyWheel.setCurrentLimits(flyWheelConstants.CURRENT_LIMIT, flyWheelConstants.CURRENT_THRESHOLD);
        leadFlyWheel.setMotorInverted(flyWheelConstants.IS_INVERTED);
        leadFlyWheel.getMeasurements().setGearRatio(flyWheelConstants.GEAR_RATIO);
        leadFlyWheel.setPIDF(flyWheelConstants.PID);
        leadFlyWheel.setMotorIdleMode(false);
        followFlyWheel = new MarinersTalonFX("Shooter/Follow flywheel Motor", flyWheelConstants.CONTROLLER_LOCATION, flyWheelConstants.SEC_MOTOR_ID);
        followFlyWheel.setCurrentLimits(flyWheelConstants.CURRENT_LIMIT, flyWheelConstants.CURRENT_THRESHOLD);
        followFlyWheel.getMeasurements().setGearRatio(flyWheelConstants.GEAR_RATIO);
        followFlyWheel.setMotorAsFollower(leadFlyWheel, flyWheelConstants.IS_FOLLOWER_INVERTED_FROM_LEAD);
        followFlyWheel.setMotorIdleMode(false);
    }

    @Override
    public void setRPS(double setpointRps, double ffVolts) {
        leadFlyWheel.setReference(setpointRps, ControlMode.Velocity, ffVolts);
    }
    @Override
    public void update(flyWheelInputs inputs) {
        inputs.currentRPM = leadFlyWheel.getVelocity() * 60.0;
        inputs.current = flyWheelConstants.getCurrent(leadFlyWheel);
    }
    @Override
    public void setVoltage(double volts) {
        leadFlyWheel.setVoltage(volts);
    }
    @Override
    public void setDutyCycle(double dutyCycle) {
        leadFlyWheel.setDutyCycle(dutyCycle);
    }
    
}
