package frc.robot.subsystems.Shooter.hood;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;

import edu.wpi.first.wpilibj.DriverStation;
import frc.util.MarinersController.MarinersController.ControlMode;
import frc.util.MarinersController.MarinersTalonFX;

/** The hood TalonFX. It brakes when stopped and has soft limits both on the RIO and on the Talon. */
public class HoodIOReal implements HoodIO {
    private final MarinersTalonFX hoodMotor;

    /** Creates and configures the hood motor, with the soft limits on. */
    public HoodIOReal() {
        hoodMotor = new MarinersTalonFX("Shooter/Hood Motor", HoodConstants.CONTROLLER_LOCATION, HoodConstants.MOTOR_ID,
                HoodConstants.GEAR_RATIO);
        hoodMotor.setCurrentLimits(HoodConstants.CURRENT_LIMIT, HoodConstants.CURRENT_THRESHOLD);
        hoodMotor.setMotorInverted(HoodConstants.IS_INVERTED);

        hoodMotor.enableSoftLimits(0, HoodConstants.MAX_OPEN_HOOD_ROTATIONS);
        hoodMotor.setMotorIdleMode(true);
        hoodMotor.setPIDF(HoodConstants.PID);
        hoodMotor.setMaxMinOutput(HoodConstants.MAX_OUTPUT_VOLTS, -HoodConstants.MAX_OUTPUT_VOLTS);
        applyTalonSoftLimits(true);
        hoodMotor.getMotor().getStatorCurrent().setUpdateFrequency(50);
    }

    @Override
    public void setSoftLimitsEnabled(boolean enabled) {
        if (enabled) {
            hoodMotor.enableSoftLimits(0, HoodConstants.MAX_OPEN_HOOD_ROTATIONS);
        } else {
            hoodMotor.disableSoftLimits();
        }
        applyTalonSoftLimits(enabled);
    }

    /**
     * Sets the Talon's own soft limits (in motor rotations): forward at fully open, reverse slightly below closed.
     *
     * @param enabled true to turn the limits on
     */
    private void applyTalonSoftLimits(boolean enabled) {
        SoftwareLimitSwitchConfigs limits = new SoftwareLimitSwitchConfigs()
                .withForwardSoftLimitThreshold(HoodConstants.MAX_OPEN_HOOD_ROTATIONS * HoodConstants.GEAR_RATIO)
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
    public void update(HoodIOInputs inputs) {
        inputs.hoodOpen = hoodMotor.getPosition();
        inputs.hoodVelocity = hoodMotor.getVelocity();
        inputs.hoodStatorCurrent = hoodMotor.getMotor().getStatorCurrent().getValueAsDouble();
    }

    @Override
    public void setDutyCycle(double dutyCycle) {
        hoodMotor.setDutyCycle(dutyCycle);
    }

    @Override
    public void stop() {
        hoodMotor.stopMotor();
    }
}
