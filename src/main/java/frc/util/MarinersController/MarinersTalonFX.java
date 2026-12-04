package frc.util.MarinersController;

import java.util.LinkedList;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.*;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import frc.util.PIDFGains;

/**
 * A {@link MarinersController} for a CTRE TalonFX (Kraken / Falcon). Position, velocity and acceleration come from
 * the motor's built-in encoder unless {@link #setMeasurements} replaces them.
 */
public class MarinersTalonFX extends MarinersController {

    private static final int DEVICE_TEMP_UPDATE_HZ = 10;
    private static final int SUPPLY_CURRENT_UPDATE_HZ = 10;
    private static final int STATOR_CURRENT_UPDATE_HZ = 10;
    private static final int SUPPLY_VOLTAGE_UPDATE_HZ = 10;
    private static final int MOTOR_VOLTAGE_UPDATE_HZ = 50;
    private static final int DUTY_CYCLE_UPDATE_HZ = 100;

    private final TalonFX motor;

    /** Kept so each partial config change doesn't lose the other settings. */
    private final TalonFXConfiguration config = new TalonFXConfiguration();

    private final StatusSignal<Temperature> deviceTemp;
    private final StatusSignal<Current> supplyCurrent;
    private final StatusSignal<Current> statorCurrent;
    private final StatusSignal<Voltage> supplyVoltage;
    private final StatusSignal<Voltage> motorVoltage;
    private final StatusSignal<Double> dutyCycle;

    /** The logging signals, refreshed together in {@link #updateInputs}. */
    private final BaseStatusSignal[] signals;

    /**
     * Creates measurements from the motor's built-in position, velocity and acceleration signals.
     *
     * @param gearRatio motor rotations per mechanism rotation
     * @return the measurements
     */
    private MarinersMeasurements createMeasurement(double gearRatio) {
        return new MarinersMeasurementsCTRE(
                motor.getPosition(),
                motor.getVelocity(),
                motor.getAcceleration(),
                gearRatio
        );
    }

    /**
     * Creates the controller without PID gains.
     *
     * @param name      the motor name (for logging)
     * @param location  where closed-loop control is calculated
     * @param id        the CAN id
     * @param gearRatio motor rotations per mechanism rotation
     */
    public MarinersTalonFX(String name, ControllerLocation location, int id, double gearRatio) {
        super(name, location);

        this.motor = createMotor(id);

        this.deviceTemp = motor.getDeviceTemp();
        this.supplyCurrent = motor.getSupplyCurrent();
        this.statorCurrent = motor.getStatorCurrent();
        this.supplyVoltage = motor.getSupplyVoltage();
        this.motorVoltage = motor.getMotorVoltage();
        this.dutyCycle = motor.getDutyCycle();

        LinkedList<BaseStatusSignal> signalList = new LinkedList<>();

        signalList.add(deviceTemp);
        signalList.add(supplyCurrent);
        signalList.add(statorCurrent);
        signalList.add(supplyVoltage);
        signalList.add(motorVoltage);
        signalList.add(dutyCycle);

        this.signals = new BaseStatusSignal[signalList.size()];

        signalList.toArray(this.signals);

        super.setMeasurements(createMeasurement(gearRatio));
    }

    /**
     * Creates the controller without PID gains and a gear ratio of 1.
     *
     * @param name     the motor name (for logging)
     * @param location where closed-loop control is calculated
     * @param id       the CAN id
     */
    public MarinersTalonFX(String name, ControllerLocation location, int id) {
        this(name, location, id, 1);
    }

    /**
     * Creates the controller with PID gains and a gear ratio of 1.
     *
     * @param name     the motor name (for logging)
     * @param location where closed-loop control is calculated
     * @param id       the CAN id
     * @param gains    the PID gains (volts per mechanism unit)
     */
    public MarinersTalonFX(String name, ControllerLocation location, int id, PIDFGains gains) {
        this(name, location, id, gains, 1);
    }

    /**
     * Creates the controller with PID gains.
     *
     * @param name      the motor name (for logging)
     * @param location  where closed-loop control is calculated
     * @param id        the CAN id
     * @param gains     the PID gains (volts per mechanism unit)
     * @param gearRatio motor rotations per mechanism rotation
     */
    public MarinersTalonFX(String name, ControllerLocation location, int id, PIDFGains gains, double gearRatio) {
        this(name, location, id, gearRatio);

        setPIDF(gains);
    }

    /**
     * Gets the underlying CTRE motor object.
     *
     * @return the TalonFX
     */
    public TalonFX getMotor() {
        return motor;
    }

    /**
     * Creates the TalonFX, resets it to the default config and sets the signal update rates.
     *
     * @param id the CAN id
     * @return the configured TalonFX
     */
    private TalonFX createMotor(int id) {
        TalonFX talonFX = new TalonFX(id);

        talonFX.getConfigurator().apply(new TalonFXConfiguration());

        StatusCode error;

        // Position, velocity and acceleration update as fast as the controller runs.
        error = talonFX.getPosition().setUpdateFrequency(runHz);
        reportError("Error setting position update frequency", error);

        error = talonFX.getVelocity().setUpdateFrequency(runHz);
        reportError("Error setting velocity update frequency", error);

        error = talonFX.getAcceleration().setUpdateFrequency(runHz);
        reportError("Error setting acceleration update frequency", error);

        error = talonFX.getDeviceTemp().setUpdateFrequency(DEVICE_TEMP_UPDATE_HZ);
        reportError("Error setting temperature update frequency", error);

        error = talonFX.getSupplyCurrent().setUpdateFrequency(SUPPLY_CURRENT_UPDATE_HZ);
        reportError("Error setting supply current update frequency", error);

        error = talonFX.getStatorCurrent().setUpdateFrequency(STATOR_CURRENT_UPDATE_HZ);
        reportError("Error setting stator current update frequency", error);

        error = talonFX.getSupplyVoltage().setUpdateFrequency(SUPPLY_VOLTAGE_UPDATE_HZ);
        reportError("Error setting supply voltage update frequency", error);

        error = talonFX.getMotorVoltage().setUpdateFrequency(MOTOR_VOLTAGE_UPDATE_HZ);
        reportError("Error setting motor voltage update frequency", error);

        error = talonFX.getDutyCycle().setUpdateFrequency(DUTY_CYCLE_UPDATE_HZ);
        reportError("Error setting duty cycle update frequency", error);

        error = talonFX.optimizeBusUtilization();
        reportError("Error optimizing bus utilization", error);

        return talonFX;
    }

    /**
     * Sends the P, I and D gains to slot 0, converted from volts per mechanism unit to the Talon's units
     * (divided by the gear ratio and by 12). kF is not sent; the feedforward is added to each request instead.
     *
     * @param gains the PID gains
     */
    @Override
    protected void setPIDFMotor(PIDFGains gains) {
        Slot0Configs slot0 = new Slot0Configs();

        slot0.kP = gains.getP() / measurements.getGearRatio() / 12;
        slot0.kI = gains.getI() / measurements.getGearRatio() / 12;
        slot0.kD = gains.getD() / measurements.getGearRatio() / 12;

        StatusCode error = motor.getConfigurator().apply(slot0);
        reportError("Error setting PIDF gains", error);
    }

    /**
     * Sets and enables the stator and supply current limits.
     *
     * @param currentLimit     the stator current limit (amps)
     * @param currentThreshold the supply current limit (amps)
     */
    @Override
    public void setCurrentLimits(int currentLimit, int currentThreshold) {
        CurrentLimitsConfigs limit = config.CurrentLimits;

        limit.StatorCurrentLimit = currentLimit;
        limit.SupplyCurrentLimit = currentThreshold;

        limit.SupplyCurrentLimitEnable = true;
        limit.StatorCurrentLimitEnable = true;

        StatusCode error = motor.getConfigurator().apply(limit);
        reportError("Error setting current limits", error);
    }

    /**
     * Sets the Talon's peak duty cycle and voltage outputs.
     *
     * @param max the highest output in volts
     * @param min the lowest output in volts (always used as a reverse limit)
     */
    @Override
    protected void setMaxMinOutputMotor(double max, double min) {
        applyPeakOutputs(config, max, min);

        StatusCode error = motor.getConfigurator().apply(config);
        reportError("Error setting max and min output", error);
    }

    /**
     * Writes the peak outputs into the config. The reverse peaks must be negative: the Talon clamps every
     * output between PeakReverse and PeakForward, so a positive PeakReverseVoltage turns even a 0 V request
     * into a forward push.
     *
     * @param config the config to change
     * @param max    the max output in volts
     * @param min    the min output in volts (its sign is ignored, it is always used as a reverse limit)
     */
    static void applyPeakOutputs(TalonFXConfiguration config, double max, double min) {
        config.MotorOutput.PeakForwardDutyCycle = max / 12;
        config.MotorOutput.PeakReverseDutyCycle = -Math.abs(min / 12);

        config.Voltage.PeakForwardVoltage = max;
        config.Voltage.PeakReverseVoltage = -Math.abs(min);
    }

    /**
     * Sets the motor direction.
     *
     * @param inverted true for counter-clockwise positive, false for clockwise positive
     */
    @Override
    public void setMotorInverted(boolean inverted) {
        MotorOutputConfigs motorOutputConfig = config.MotorOutput;

        motorOutputConfig.Inverted =
                inverted ? InvertedValue.CounterClockwise_Positive : InvertedValue.Clockwise_Positive;

        StatusCode error = motor.getConfigurator().apply(motorOutputConfig);
        reportError("Error setting motor inverted", error);
    }

    /** Sets the built-in encoder to 0. */
    @Override
    public void resetMotorEncoder() {
        motor.setPosition(0);
    }

    /**
     * Sets the Talon's neutral deadband.
     *
     * @param deadBand the deadband as a duty cycle (its sign is ignored)
     */
    @Override
    protected void setMotorDeadBandDutyCycleMotor(double deadBand) {
        MotorOutputConfigs motorOutputConfig = config.MotorOutput;

        motorOutputConfig.DutyCycleNeutralDeadband = Math.abs(deadBand);

        StatusCode error = motor.getConfigurator().apply(motorOutputConfig);
        reportError("Error setting deadband", error);
    }

    /**
     * Sets brake or coast. Also saved in the config so the stopped output (StaticBrake / CoastOut) matches.
     *
     * @param brake true to brake, false to coast
     */
    @Override
    public void setMotorIdleMode(boolean brake) {
        NeutralModeValue mode = brake ? NeutralModeValue.Brake : NeutralModeValue.Coast;

        config.MotorOutput.NeutralMode = mode;
        motor.setNeutralMode(mode);
    }

    /**
     * Reads current, voltage, power, temperature and duty cycle for logging.
     *
     * @param inputs the readings to fill
     */
    @Override
    protected void updateInputs(MotorInputs inputs) {
        BaseStatusSignal.refreshAll(signals);

        inputs.currentDraw = supplyCurrent.getValueAsDouble();
        inputs.currentOutput = statorCurrent.getValueAsDouble();
        inputs.voltageOutput = motorVoltage.getValueAsDouble();
        inputs.voltageInput = supplyVoltage.getValueAsDouble();
        inputs.powerDraw = inputs.currentDraw * inputs.voltageInput;
        inputs.powerOutput = inputs.currentOutput * inputs.voltageOutput;
        inputs.temperature = deviceTemp.getValueAsDouble();
        inputs.dutyCycle = dutyCycle.getValueAsDouble();
    }

    /**
     * Makes the Talon follow another Talon.
     *
     * @param master the TalonFX to follow
     * @param invert true to spin opposite to the master
     */
    @Override
    protected void setMotorFollower(MarinersController master, boolean invert) {
        MarinersTalonFX base = (MarinersTalonFX) master;

        Follower follower = new Follower(
                base.getMotor().getDeviceID(),
                invert ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned
        );

        StatusCode error = motor.setControl(follower);
        reportError("Error setting follower", error);
    }

    /** Stops the Talon right away. */
    @Override
    protected void stopMotorOutput() {
        motor.stopMotor();
    }

    /**
     * Reports an error only if the status code is not OK.
     *
     * @param message what was being done
     * @param error   the status code returned by the Talon
     */
    private void reportError(String message, StatusCode error) {
        if (error != StatusCode.OK) {
            super.reportError(message, error.name());
        }
    }

    /**
     * Sends a control request: PositionVoltage / VelocityVoltage (with feedforward) for closed loop, VoltageOut,
     * DutyCycleOut, or StaticBrake / CoastOut (matching the idle mode) for anything else.
     *
     * @param motorOutput the output (motor rotations for closed loop, volts, or duty cycle)
     * @param controlMode how to interpret the output
     * @param feedForward extra volts for closed loop
     */
    @Override
    protected void setOutput(double motorOutput, ControlMode controlMode, double feedForward) {
        ControlRequest request = switch (controlMode) {
            case Position, ProfiledPosition -> new PositionVoltage(motorOutput).withFeedForward(feedForward);
            case Velocity, ProfiledVelocity -> new VelocityVoltage(motorOutput).withFeedForward(feedForward);
            case Voltage -> new VoltageOut(motorOutput);
            case DutyCycle -> new DutyCycleOut(motorOutput);
            default -> config.MotorOutput.NeutralMode == NeutralModeValue.Brake ?
                    new StaticBrake() :
                    new CoastOut();
        };

        StatusCode error = motor.setControl(request);
        reportError("Error setting motor output", error);
    }
}
