package frc.robot.subsystems.Intake.rackAndPinion;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.wpilibj.DriverStation;
import frc.util.MarinersController.MarinersController.ControlMode;
import frc.util.MarinersController.MarinersTalonFX;

/** The rack-and-pinion TalonFX, with Talon soft limits between 0 (in) and full travel. */
public class RackAndPinionIOReal implements RackAndPinionIO {
    private final MarinersTalonFX pinionMotor;

    private final Debouncer stallCurrentDebouncer =
            new Debouncer(RackAndPinionConstants.STALL_DEBOUNCE_SECONDS, DebounceType.kRising);
    private final Debouncer stallEncoderDebouncer =
            new Debouncer(RackAndPinionConstants.STALL_DEBOUNCE_SECONDS, DebounceType.kRising);

    /** The position on the previous update, used to see if the motor is moving. */
    private double lastEncoderPosition = 0;

    /** Creates and configures the motor. */
    public RackAndPinionIOReal() {
        pinionMotor = new MarinersTalonFX("pinionMotor", RackAndPinionConstants.CONTROLLER_LOCATION,
                RackAndPinionConstants.MOTOR_ID, RackAndPinionConstants.PID);
        pinionMotor.setCurrentLimits(RackAndPinionConstants.CURRENT_LIMIT, RackAndPinionConstants.CURRENT_THRESHOLD);
        applyTalonSoftLimits();
        pinionMotor.setMotorIdleMode(true);
        pinionMotor.getMotor().getStatorCurrent().setUpdateFrequency(50);
        pinionMotor.setProfile(RackAndPinionConstants.PROFILE_CONSTRAINTS);
    }

    @Override
    public void resetAngleEncoder() {
        pinionMotor.resetMotorEncoder();
    }

    @Override
    public void extendTo(double position, double pushVolts) {
        pinionMotor.setReference(position, ControlMode.ProfiledPosition, pushVolts);
    }

    @Override
    public void update(RackAndPinionInputs inputs) {
        inputs.PinionRotation = pinionMotor.getPosition();
        inputs.current = Math.abs(pinionMotor.getMotor().getStatorCurrent().getValueAsDouble());
        inputs.currentStalled = isCurrentStalled(inputs.current);
        inputs.enchoderStalled = isEncoderStalled(inputs.PinionRotation);
    }

    @Override
    public void stop() {
        pinionMotor.stopMotor();
    }

    /**
     * Checks whether the current has been high for the stall debounce time. Call once per loop.
     *
     * @param current the stator current (amps)
     * @return true after {@link RackAndPinionConstants#STALL_DEBOUNCE_SECONDS} above the stall current
     */
    private boolean isCurrentStalled(double current) {
        return stallCurrentDebouncer.calculate(current > RackAndPinionConstants.STALL_CURRENT_AMPS);
    }

    /**
     * Checks whether the position has barely changed for the stall debounce time. Call once per loop.
     *
     * @param encoderPosition the position (rotations)
     * @return true after {@link RackAndPinionConstants#STALL_DEBOUNCE_SECONDS} of almost no movement
     */
    private boolean isEncoderStalled(double encoderPosition) {
        double change = Math.abs(encoderPosition - lastEncoderPosition);
        lastEncoderPosition = encoderPosition;
        return stallEncoderDebouncer.calculate(change < RackAndPinionConstants.STALL_POSITION_CHANGE_ROTATIONS);
    }

    /** Sets the Talon's own soft limits: forward at 0 (in), reverse at full travel (out). */
    private void applyTalonSoftLimits() {
        SoftwareLimitSwitchConfigs limits = new SoftwareLimitSwitchConfigs()
                .withForwardSoftLimitThreshold(0)
                .withForwardSoftLimitEnable(true)
                .withReverseSoftLimitThreshold(RackAndPinionConstants.FULL_TRAVEL_ROTATIONS)
                .withReverseSoftLimitEnable(true);

        StatusCode error = pinionMotor.getMotor().getConfigurator().apply(limits);
        if (!error.isOK()) {
            DriverStation.reportError("RackAndPinion: failed to set Talon soft limits: " + error, false);
        }
    }
}
