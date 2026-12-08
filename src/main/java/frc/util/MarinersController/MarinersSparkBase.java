package frc.util.MarinersController;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.ClosedLoopConfig;
import com.revrobotics.spark.config.SignalsConfig;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig;

import frc.util.PIDFGains;

/**
 * A {@link MarinersController} for a REV Spark Max or Spark Flex. Position and velocity come from the motor's
 * built-in encoder (velocity converted from RPM to rotations per second).
 */
public class MarinersSparkBase extends MarinersController {

    private static final int APPLIED_OUTPUT_PERIOD_MS = 10;
    private static final int PRIMARY_ENCODER_POSITION_PERIOD_MS = 20;
    private static final int PRIMARY_ENCODER_VELOCITY_PERIOD_MS = 20;
    private static final int BUS_VOLTAGE_PERIOD_MS = 20;
    private static final int FAULTS_PERIOD_MS = 20;
    private static final int MOTOR_TEMPERATURE_PERIOD_MS = 20;

    /** Estimated power lost in the controller, used to estimate the supply current for logging. */
    private static final double ENERGY_LOSS_WATTS = 1;

    /** Which Spark the motor is plugged into. */
    public enum MotorType {
        SPARK_MAX,
        SPARK_FLEX
    }

    private final SparkBase motor;

    /** Kept so each config change re-applies all the earlier settings too. */
    private final SparkBaseConfig config;

    /**
     * Uses the built-in encoder for the measurements.
     *
     * @param gearRatio the value every measurement is divided by
     */
    private void setMeasurements(double gearRatio) {
        RelativeEncoder encoder = motor.getEncoder();

        super.setMeasurements(
                new MarinersMeasurements(
                        encoder::getPosition,
                        () -> encoder.getVelocity() / 60, // the Spark reports RPM
                        gearRatio
                )
        );
    }

    /**
     * Sets the control frame period (from the controller rate), the status frame periods and 12 V voltage
     * compensation, and resets the safe parameters.
     */
    private void configSparkBase() {
        setRunHzMotor(getRunHz());

        SignalsConfig signalsConfig = config.signals;

        signalsConfig.appliedOutputPeriodMs(APPLIED_OUTPUT_PERIOD_MS)
                .primaryEncoderPositionPeriodMs(PRIMARY_ENCODER_POSITION_PERIOD_MS)
                .primaryEncoderVelocityPeriodMs(PRIMARY_ENCODER_VELOCITY_PERIOD_MS)
                .busVoltagePeriodMs(BUS_VOLTAGE_PERIOD_MS)
                .faultsPeriodMs(FAULTS_PERIOD_MS)
                .motorTemperaturePeriodMs(MOTOR_TEMPERATURE_PERIOD_MS);

        config.voltageCompensation(12);

        // Sent twice, as it always has been.
        applyConfig("Error configuring motor", ResetMode.kResetSafeParameters);
        applyConfig("Error configuring motor", ResetMode.kResetSafeParameters);
    }

    /**
     * Sends the whole config to the Spark (without saving it to flash) and reports any error. REVLib throws an
     * IllegalStateException for every config error except a timeout; it is caught here so that one bad Spark (not on
     * the CAN bus, old firmware, a rejected setting, ...) shows an error instead of stopping the robot code from
     * starting.
     *
     * @param message   what is being configured, for the error message
     * @param resetMode whether to reset the safe parameters to their defaults first
     */
    private void applyConfig(String message, ResetMode resetMode) {
        REVLibError error;
        try {
            error = motor.configure(config, resetMode, PersistMode.kNoPersistParameters);
        } catch (IllegalStateException e) {
            super.reportError(message, e.getMessage());
            return;
        }
        reportError(message, error);
    }

    /**
     * Creates the controller without PID gains (only duty cycle and voltage work until {@link #setPIDF} is called)
     * and a gear ratio of 1.
     *
     * @param name        the motor name (for logging)
     * @param location    where closed-loop control is calculated
     * @param id          the CAN id
     * @param isBrushless true for a brushless motor, false for brushed
     * @param type        Spark Max or Spark Flex
     */
    public MarinersSparkBase(String name, ControllerLocation location, int id, boolean isBrushless, MotorType type) {
        super(name, location);

        config = switch (type) {
            case SPARK_MAX -> new SparkMaxConfig();
            case SPARK_FLEX -> new SparkFlexConfig();
        };

        SparkLowLevel.MotorType motorType =
                isBrushless ? SparkLowLevel.MotorType.kBrushless : SparkLowLevel.MotorType.kBrushed;

        motor = switch (type) {
            case SPARK_MAX -> new SparkMax(id, motorType);
            case SPARK_FLEX -> new SparkFlex(id, motorType);
        };

        configSparkBase();

        setMeasurements(1);
    }

    /**
     * Creates the controller with PID gains.
     *
     * @param name        the motor name (for logging)
     * @param location    where closed-loop control is calculated
     * @param id          the CAN id
     * @param isBrushless true for a brushless motor, false for brushed
     * @param type        Spark Max or Spark Flex
     * @param gains       the PID gains (volts per mechanism unit)
     * @param gearRatio   the value every measurement is divided by
     */
    public MarinersSparkBase(String name, ControllerLocation location, int id, boolean isBrushless, MotorType type,
                             PIDFGains gains, double gearRatio) {
        this(name, location, id, isBrushless, type);

        super.setPIDF(gains);

        setMeasurements(gearRatio);
    }

    /**
     * Creates the controller with PID gains and a gear ratio of 1.
     *
     * @param name        the motor name (for logging)
     * @param location    where closed-loop control is calculated
     * @param id          the CAN id
     * @param isBrushless true for a brushless motor, false for brushed
     * @param type        Spark Max or Spark Flex
     * @param gains       the PID gains (volts per mechanism unit)
     */
    public MarinersSparkBase(String name, ControllerLocation location, int id, boolean isBrushless, MotorType type,
                             PIDFGains gains) {
        this(name, location, id, isBrushless, type, gains, 1);
    }

    /**
     * Sets the smart current limit and the secondary (hard) current limit.
     *
     * @param currentLimit     the limit the motor tries to stay under (amps)
     * @param currentThreshold above this the Spark cuts the output for a moment (amps)
     */
    @Override
    public void setCurrentLimits(int currentLimit, int currentThreshold) {
        config.smartCurrentLimit(currentLimit);

        config.secondaryCurrentLimit(currentThreshold);

        applyConfig("Error configuring motor current limits", ResetMode.kNoResetSafeParameters);
    }

    /**
     * Reports an error only if the REV error is not kOk.
     *
     * @param message what was being done
     * @param error   the error returned by the Spark
     */
    private void reportError(String message, REVLibError error) {
        if (error != REVLibError.kOk) {
            super.reportError(message, error.name());
        }
    }

    /**
     * Gets the underlying REV motor object.
     *
     * @return the Spark
     */
    public SparkBase getMotor() {
        return motor;
    }

    /**
     * Reads current, voltage, power, temperature, duty cycle and the last error for logging. The supply current
     * is estimated from the output power plus {@link #ENERGY_LOSS_WATTS}.
     *
     * @param inputs the readings to fill
     */
    @Override
    protected void updateInputs(MotorInputs inputs) {
        inputs.currentOutput = motor.getOutputCurrent();
        inputs.dutyCycle = motor.getAppliedOutput();
        inputs.voltageInput = motor.getBusVoltage();
        inputs.voltageOutput = inputs.dutyCycle * inputs.voltageInput;
        inputs.temperature = motor.getMotorTemperature();
        inputs.currentDraw = ((inputs.currentOutput * inputs.voltageInput + ENERGY_LOSS_WATTS) / inputs.voltageInput);
        inputs.powerOutput = inputs.voltageOutput * inputs.currentOutput;
        inputs.powerDraw = inputs.voltageInput * inputs.currentDraw;

        inputs.currentFaults = motor.getLastError().name();
    }

    /**
     * Makes the Spark follow another Spark.
     *
     * @param master the MarinersSparkBase to follow
     * @param invert true to spin opposite to the master
     * @throws IllegalArgumentException if the master is not a MarinersSparkBase
     */
    @Override
    protected void setMotorFollower(MarinersController master, boolean invert) {
        if (master.getClass() != MarinersSparkBase.class) {
            throw new IllegalArgumentException("cannot set a motor as follower to a different kind of motor");
        }

        MarinersSparkBase base = (MarinersSparkBase) master;

        config.follow(base.getMotor(), invert);

        applyConfig("Error configuring motor follower", ResetMode.kNoResetSafeParameters);
    }

    /**
     * Sets brake or coast.
     *
     * @param brake true to brake, false to coast
     */
    @Override
    public void setMotorIdleMode(boolean brake) {
        IdleMode mode = brake ? IdleMode.kBrake : IdleMode.kCoast;

        config.idleMode(mode);

        applyConfig("Error configuring motor idle mode", ResetMode.kNoResetSafeParameters);
    }

    /** Stops the Spark right away. */
    @Override
    protected void stopMotorOutput() {
        motor.stopMotor();
    }

    /**
     * Sends P, I, D and iZone to the Spark's closed loop, converted from volts per mechanism unit to duty cycle per
     * motor unit (divided by the gear ratio and by 12). kF is not sent; the feedforward is added to each request.
     *
     * @param gains the PID gains
     */
    @Override
    protected void setPIDFMotor(PIDFGains gains) {
        ClosedLoopConfig controller = config.closedLoop;

        controller.p(gains.getP() / measurements.getGearRatio() / 12);
        controller.i(gains.getI() / measurements.getGearRatio() / 12);
        controller.d(gains.getD() / measurements.getGearRatio() / 12);
        controller.iZone(gains.getIZone() / measurements.getGearRatio() / 12);

        applyConfig("Error configuring motor PID", ResetMode.kNoResetSafeParameters);
    }

    /**
     * Sets the Spark's closed-loop output range (as a duty cycle, volts / 12).
     *
     * @param max the highest output in volts
     * @param min the lowest output in volts (always used as a negative limit)
     */
    @Override
    protected void setMaxMinOutputMotor(double max, double min) {
        ClosedLoopConfig controller = config.closedLoop;

        controller.outputRange(-Math.abs(min) / 12, max / 12);

        applyConfig("Error configuring motor output range", ResetMode.kNoResetSafeParameters);
    }

    /**
     * Sparks have no deadband setting: only warns (the RIO-side deadband still applies).
     *
     * @param deadBand ignored
     */
    @Override
    protected void setMotorDeadBandDutyCycleMotor(double deadBand) {
        reportWarning("Dead band for spark controllers is only available for controllers running on rio");
    }

    /**
     * Sets the motor direction.
     *
     * @param inverted true to invert the motor
     */
    @Override
    public void setMotorInverted(boolean inverted) {
        config.inverted(inverted);

        applyConfig("Error configuring motor inverted", ResetMode.kNoResetSafeParameters);
    }

    /** Sets the built-in encoder to 0. */
    @Override
    public void resetMotorEncoder() {
        motor.getEncoder().setPosition(0);
    }

    /**
     * Sends the control frame as often as the controller runs. The status frames (encoder, current, temperature)
     * keep their fixed periods.
     *
     * @param hz the new controller rate (Hz)
     */
    @Override
    protected void setRunHzMotor(double hz) {
        motor.setControlFramePeriodMs((int) (1000 / hz));
    }

    /**
     * Sends a setpoint to the Spark's closed loop (slot 0) with a feedforward: kVoltage, kPosition, kVelocity, or
     * kDutyCycle for anything else.
     *
     * @param output      the output (motor units for closed loop, volts, or duty cycle)
     * @param controlMode how to interpret the output
     * @param feedForward extra volts for closed loop
     */
    @Override
    protected void setOutput(double output, ControlMode controlMode, double feedForward) {
        SparkBase.ControlType controlType = switch (controlMode) {
            case Voltage -> SparkBase.ControlType.kVoltage;
            case Position, ProfiledPosition -> SparkBase.ControlType.kPosition;
            case Velocity, ProfiledVelocity -> SparkBase.ControlType.kVelocity;
            default -> SparkBase.ControlType.kDutyCycle;
        };

        REVLibError error =
                motor.getClosedLoopController().setSetpoint(output, controlType, ClosedLoopSlot.kSlot0, feedForward);

        reportError("Error setting motor output", error);
    }
}
