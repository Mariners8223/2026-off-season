package frc.robot.subsystems.Shooter.hood;

import com.ctre.phoenix6.StatusCode; 
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs; 

import edu.wpi.first.wpilibj.DriverStation; 
import frc.util.MarinersController.MarinersTalonFX;
import frc.util.MarinersController.MarinersController.ControlMode;

public class hoodIOReal implements hoodIO {
    private final MarinersTalonFX hoodMotor;
    public hoodIOReal() {
        hoodMotor = new MarinersTalonFX("Shooter/Hood Motor", hoodConstants.CONTROLLER_LOCATION, hoodConstants.MOTOR_ID, hoodConstants.GEAR_RATIO);
        hoodMotor.setCurrentLimits(hoodConstants.CURRENT_LIMIT, hoodConstants.CURRENT_THRESHOLD);
        hoodMotor.setMotorInverted(hoodConstants.IS_INVERTED);

        hoodMotor.enableSoftLimits(0, hoodConstants.MAX_ANGLE_MOVEMENT_IN_MOTOR_ROTATIONS);
        hoodMotor.setMotorIdleMode(true);
        hoodMotor.setPIDF(hoodConstants.PID);
        hoodMotor.setMaxMinOutput(hoodConstants.HOOD_SPEED, -hoodConstants.HOOD_SPEED);
        applyTalonSoftLimits(true);
        hoodMotor.getMotor().getStatorCurrent().setUpdateFrequency(50);
    }

    @Override
    public void setSoftLimitsEnabled(boolean enabled) {
        if (enabled) {
            hoodMotor.enableSoftLimits(0, hoodConstants.MAX_ANGLE_MOVEMENT_IN_MOTOR_ROTATIONS);
        } else {
            hoodMotor.disableSoftLimits();
        }
        applyTalonSoftLimits(enabled);
    }


    private void applyTalonSoftLimits(boolean enabled) {
        SoftwareLimitSwitchConfigs limits = new SoftwareLimitSwitchConfigs()
            .withForwardSoftLimitThreshold(hoodConstants.MAX_ANGLE_MOVEMENT_IN_MOTOR_ROTATIONS * hoodConstants.GEAR_RATIO)
            .withForwardSoftLimitEnable(enabled)
            .withReverseSoftLimitThreshold(-0.05)
            .withReverseSoftLimitEnable(enabled);
            

        StatusCode error = hoodMotor.getMotor().getConfigurator().apply(limits);
        if (!error.isOK()) {
            DriverStation.reportError("Hood: failed to set Talon soft limits: " + error, false);
        }
    }
    @Override
    public void resetAngleEncoder() {
        hoodMotor.resetMotorEncoder();
    }
    @Override
    public void openToPosition(double openPosition) {
        hoodMotor.setReference(openPosition, ControlMode.Position);
    }
    @Override
    public void update(hoodIOInputs inputs) {
        inputs.hoodOpen = hoodMotor.getPosition();
        inputs.hoodVelocity = hoodMotor.getVelocity();
        inputs.hoodStatorCurrent = hoodMotor.getMotor().getStatorCurrent().getValueAsDouble();
    }
    @Override
    public void setVoltage(double volts) {
        hoodMotor.setVoltage(volts);
    }
    @Override
    public void setDutyCycle(double dutyCycle) {
        hoodMotor.setDutyCycle(dutyCycle);
    }
}