package frc.robot.subsystems.Intake.rackAndPinion;

import frc.util.MarinersController.MarinersTalonFX;
import frc.util.MarinersController.MarinersController.ControlMode;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;

import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.DriverStation;

public class rackAndPinionIOReal implements rackAndPinionIO {
    private final MarinersTalonFX pinionMotor;

    public rackAndPinionIOReal(){
        pinionMotor = new MarinersTalonFX("pinionMotor", rackAndPinionConstants.CONTROLLER_LOCATION,
                rackAndPinionConstants.motorID, rackAndPinionConstants.PID);
        pinionMotor.setCurrentLimits(rackAndPinionConstants.currentLimit, rackAndPinionConstants.currentThreshhold);
        applyTalonSoftLimits();
        pinionMotor.getMotor().getStatorCurrent().setUpdateFrequency(50);
pinionMotor.setProfile(new TrapezoidProfile.Constraints(rackAndPinionConstants.MAX_VELOCITY, rackAndPinionConstants.MAX_ACCEL));
    }
    public void resetAngleEncoder() {
        pinionMotor.resetMotorEncoder();
    }
    public void extendTo(double PinionRotation) {
        pinionMotor.setReference(PinionRotation, ControlMode.ProfiledPosition);
    }
    public void update(rackAndPinionInputs rackinputs) {
        rackinputs.PinionRotation = rackAndPinionConstants.getEnchoder(pinionMotor);
        rackinputs.current = rackAndPinionConstants.getCurrent(pinionMotor);
        rackinputs.currentStalled = rackAndPinionConstants.isCurrentStalled(rackinputs.current);
        rackinputs.enchoderStalled = rackAndPinionConstants.isEnchoderStalled(rackinputs.PinionRotation);
    }
    public void stop() {
        pinionMotor.stopMotor();
    }
    public void setDutyCycle(double dutyCycle) {
        pinionMotor.setDutyCycle(dutyCycle);
    }
    private void applyTalonSoftLimits() {
    SoftwareLimitSwitchConfigs limits = new SoftwareLimitSwitchConfigs()
        .withForwardSoftLimitThreshold(0)
        .withForwardSoftLimitEnable(true)
        .withReverseSoftLimitThreshold(rackAndPinionConstants.pinionRotation)
        .withReverseSoftLimitEnable(true);

        StatusCode error = pinionMotor.getMotor().getConfigurator().apply(limits);
        if (!error.isOK()) {
            DriverStation.reportError("RackAndPinion: failed to set Talon soft limits: " + error, false);
        }
    }
}