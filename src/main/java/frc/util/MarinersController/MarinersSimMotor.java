package frc.util.MarinersController;

import java.util.function.Supplier;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.util.PIDFGains;

/**
 * A simulated {@link MarinersController} (a WPILib {@link DCMotorSim}). Closed-loop control always runs on the RIO,
 * and the physics are stepped every time the position is read.
 */
public class MarinersSimMotor extends MarinersController {
    private final DCMotorSim motor;

    /** The master's output in volts when this motor is a follower (null otherwise). */
    private Supplier<Double> motorMasterVoltage;

    /** The last output sent to the simulated motor, in volts. */
    private double motorOutput = 0;

    /**
     * Creates measurements that step the simulation by one controller period on each position read.
     *
     * @param unitConversion motor-side rotations per mechanism unit (for example 1 / wheel circumference for meters)
     * @return the measurements
     */
    private MarinersMeasurements createMeasurement(double unitConversion) {
        return new MarinersMeasurements(
                () -> {
                    motor.update(1 / getRunHz());
                    return motor.getAngularPositionRotations();
                },
                () -> motor.getAngularVelocity().in(Units.RotationsPerSecond),
                unitConversion
        );
    }

    /**
     * Creates the simulated motor from its kV and kA.
     *
     * @param name           the motor name (for logging)
     * @param motorType      the motor model, without the reduction
     * @param kV             volts per (radian per second), in mechanism units
     * @param kA             volts per (radian per second squared), in mechanism units
     * @param motorReduction motor turns per mechanism turn (no unit conversion)
     * @param unitConversion mechanism rotations per output unit (for example 1 / wheel circumference for meters)
     */
    public MarinersSimMotor(String name, DCMotor motorType, double kV, double kA, double motorReduction,
                            double unitConversion) {
        super(name, ControllerLocation.RIO);

        motor = new DCMotorSim(LinearSystemId.createDCMotorSystem(kV, kA),
                motorType.withReduction(motorReduction));

        super.setMeasurements(createMeasurement(unitConversion));
    }

    /**
     * Sets the simulated input voltage. Only open loop is supported here, because sim motors always run their
     * closed loop on the RIO (which sends Voltage). A follower copies its master's voltage instead.
     *
     * @param output      the output (volts, or duty cycle)
     * @param controlMode how to interpret the output
     * @param feedForward ignored
     * @throws UnsupportedOperationException if a closed-loop mode is sent directly
     */
    @Override
    protected void setOutput(double output, ControlMode controlMode, double feedForward) {
        switch (controlMode) {
            case Position, ProfiledPosition, Velocity, ProfiledVelocity -> throw new UnsupportedOperationException(
                    "can't use motor controller in simulation mode for position or velocity control");
            case Stopped, Follower -> motorOutput = 0;
            case DutyCycle -> motorOutput = output * 12;
            case Voltage -> motorOutput = output;
        }

        if (motorMasterVoltage != null) {
            motorOutput = motorMasterVoltage.get();
        }

        motor.setInputVoltage(motorOutput);
    }

    /**
     * Fills the logged readings from the simulation (input voltage is always 12 V).
     *
     * @param inputs the readings to fill
     */
    @Override
    protected void updateInputs(MotorInputs inputs) {
        inputs.currentDraw = motor.getCurrentDrawAmps();
        inputs.voltageInput = 12;
        inputs.powerDraw = inputs.currentDraw * 12;
        inputs.voltageOutput = motorOutput;
        inputs.powerOutput = inputs.powerDraw;
        inputs.currentOutput = inputs.powerOutput / inputs.voltageOutput;
        inputs.temperature = 0;
        inputs.dutyCycle = motorOutput / 12;
    }

    /**
     * Makes this motor copy the master's voltage.
     *
     * @param master the simulated motor to follow
     * @param invert true to use the opposite voltage
     */
    @Override
    protected void setMotorFollower(MarinersController master, boolean invert) {
        assert master instanceof MarinersSimMotor;

        motorMasterVoltage = invert ?
                () -> -((MarinersSimMotor) master).motorOutput :
                () -> ((MarinersSimMotor) master).motorOutput;
    }

    /**
     * Does nothing in simulation.
     *
     * @param brake ignored
     */
    @Override
    public void setMotorIdleMode(boolean brake) {}

    /** Sets the simulated voltage to 0. */
    @Override
    protected void stopMotorOutput() {
        motorOutput = 0;

        motor.setInputVoltage(0);
    }

    /**
     * Does nothing in simulation (the PID runs on the RIO).
     *
     * @param gains ignored
     */
    @Override
    protected void setPIDFMotor(PIDFGains gains) {}

    /**
     * Does nothing in simulation.
     *
     * @param currentLimit     ignored
     * @param currentThreshold ignored
     */
    @Override
    public void setCurrentLimits(int currentLimit, int currentThreshold) {}

    /**
     * Does nothing in simulation (the RIO-side limits still apply).
     *
     * @param max ignored
     * @param min ignored
     */
    @Override
    protected void setMaxMinOutputMotor(double max, double min) {}

    /**
     * Does nothing in simulation (the RIO-side deadband still applies).
     *
     * @param deadBand ignored
     */
    @Override
    protected void setMotorDeadBandDutyCycleMotor(double deadBand) {}

    /**
     * Does nothing in simulation.
     *
     * @param inverted ignored
     */
    @Override
    public void setMotorInverted(boolean inverted) {}

    /** Resets the simulated position and velocity to 0. */
    @Override
    public void resetMotorEncoder() {
        motor.setState(0, 0);
    }

    /**
     * Does nothing: the simulation already steps by the current controller period on every position read.
     *
     * @param hz ignored
     */
    @Override
    protected void setRunHzMotor(double hz) {}
}
