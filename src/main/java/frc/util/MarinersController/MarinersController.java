package frc.util.MarinersController;

import java.util.HashMap;
import java.util.Objects;
import java.util.concurrent.ConcurrentLinkedQueue;
import java.util.concurrent.locks.ReentrantLock;
import java.util.function.Function;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotState;
import frc.util.PIDFGains;

/**
 * Base class for every motor on the robot (TalonFX, Spark Max / Flex and simulated motors).
 * <p>
 * Each motor runs {@link #runController()} on its own Notifier thread (started by {@link ControllerMaster}), and
 * {@link #update()} logs it once per robot loop under "Motors/&lt;name&gt;". The Notifier runs at the global rate in
 * {@link ControllerMaster} unless {@link #setRunHz(double)} gives this motor its own.
 * <p>
 * Closed-loop control can run in two places ({@link ControllerLocation}):
 * <ul>
 * <li>RIO: the PID, feedforward and static-friction voltage are calculated here and sent to the motor as volts.</li>
 * <li>MOTOR: the setpoint (times the gear ratio) and the feedforward are sent to the motor controller's own PID.</li>
 * </ul>
 * Profiled modes always run the {@link TrapezoidProfile} here. Positions and velocities are in mechanism units:
 * the motor reading divided by the gear ratio in {@link MarinersMeasurements}.
 */
public abstract class MarinersController {

    /** What the controller does with the motor. */
    public enum ControlMode {
        /** No output (the motor brakes or coasts, depending on its idle mode). */
        Stopped,

        /** Copies another motor's output (see {@link #setMotorAsFollower}). Ignores every reference. */
        Follower,

        /** Open loop, -1 (full reverse) to 1 (full forward). */
        DutyCycle,

        /** Open loop, in volts (limited by the max / min output). */
        Voltage,

        /** PID to a position (mechanism units, default rotations). */
        Position,

        /** PID to a velocity (mechanism units per second, default rotations per second). */
        Velocity,

        /** PID to a position that follows a motion profile toward the goal. */
        ProfiledPosition,

        /** PID to a velocity that follows a motion profile toward the goal. */
        ProfiledVelocity;

        /**
         * Checks whether this mode is closed loop.
         *
         * @return true for Position, Velocity and the profiled modes (they need PID gains)
         */
        public boolean needPID() {
            return this != DutyCycle && this != Voltage && this != Stopped && this != Follower;
        }

        /**
         * Checks whether this mode follows a motion profile.
         *
         * @return true for ProfiledPosition and ProfiledVelocity (they need a profile)
         */
        public boolean needMotionProfile() {
            return this == ProfiledPosition || this == ProfiledVelocity;
        }

        /**
         * Checks whether this mode controls position.
         *
         * @return true for Position and ProfiledPosition
         */
        public boolean isPositionControl() {
            return this == Position || this == ProfiledPosition;
        }
    }

    /** Where the closed-loop control is calculated (see the class comment). */
    public enum ControllerLocation {
        /** On the roboRIO: the output is sent to the motor as a voltage (more CAN traffic). */
        RIO,

        /** On the motor controller: only the setpoint and feedforward are sent (less CAN traffic). */
        MOTOR
    }

    /** Everything logged for each motor (under "Motors/&lt;name&gt;"). */
    @AutoLog
    public static class BaseControllerInputs {
        public double position = 0;
        public double velocity = 0;
        public double acceleration = 0;
        public String controlMode = "Stopped";
        public double setpoint = 0;
        public double goal = 0;
        public double temperature = 0;
        public double currentDraw = 0;
        public double currentOutput = 0;
        public double voltageOutput = 0;
        public double voltageInput = 0;
        public double powerDraw = 0;
        public double powerOutput = 0;
        public double dutyCycle = 0;
        public String currentFaults = "";
    }

    /** The motor-specific readings, filled by each subclass in {@link #updateInputs(MotorInputs)}. */
    protected static class MotorInputs {
        protected double temperature = 0;
        protected double currentDraw = 0;
        protected double currentOutput = 0;
        protected double voltageOutput = 0;
        protected double voltageInput = 0;
        protected double powerDraw = 0;
        protected double powerOutput = 0;
        protected double dutyCycle = 0;
        protected String currentFaults = "";

        /**
         * Copies these readings into the logged inputs.
         *
         * @param inputs the logged inputs to fill
         */
        protected void fillInputs(BaseControllerInputsAutoLogged inputs) {
            inputs.temperature = temperature;
            inputs.currentDraw = currentDraw;
            inputs.currentOutput = currentOutput;
            inputs.voltageOutput = voltageOutput;
            inputs.voltageInput = voltageInput;
            inputs.powerDraw = powerDraw;
            inputs.powerOutput = powerOutput;
            inputs.dutyCycle = dutyCycle;
            inputs.currentFaults = currentFaults;
        }
    }

    /** Position, velocity and acceleration of the mechanism (after the gear ratio). */
    protected MarinersMeasurements measurements = new MarinersMeasurements(() -> 0.0, 1);

    /**
     * How many times per second {@link #runController()} runs: the {@link ControllerMaster} default, or what
     * {@link #setRunHz(double)} set. Volatile because the Notifier thread reads it.
     */
    private volatile double runHz;

    /** Motor name, used in log keys ("Motors/&lt;name&gt;") and error messages. */
    public final String name;

    /** A dashboard alert waiting to be shown. */
    private record PendingAlert(String text, Alert.AlertType type) {}

    /**
     * Alerts reported since the last {@link #publishAlerts()}. Filled from any thread: errors are often reported from
     * the motors' Notifier threads.
     */
    private static final ConcurrentLinkedQueue<PendingAlert> pendingAlerts = new ConcurrentLinkedQueue<>();

    /** Every alert shown so far, by its text (main thread only). */
    private static final HashMap<String, Alert> shownAlerts = new HashMap<>();

    /** Where the closed-loop control is calculated. */
    protected final ControllerLocation location;

    /** The PID used for closed-loop control on the RIO (null until {@link #setPIDF} is called). */
    private PIDController pidController;

    /** Feedforward per setpoint unit, as a function of the measurement (multiplied by the setpoint). */
    protected Function<Double, Double> feedForward;

    /** The motion profile for the profiled modes (null until {@link #setProfile} is called). */
    private TrapezoidProfile profile;

    /** Output limits in volts: [0] = max, [1] = min (negative). */
    private double[] maxMinOutput = {12, -12};

    /** Guards controlMode, setpoint and goal (written by robot code, read by the Notifier thread). */
    private final ReentrantLock setpointLock = new ReentrantLock();

    /** Guards the measurements (updated by the Notifier thread, read by robot code). */
    private final ReentrantLock measurementLock = new ReentrantLock();

    protected ControlMode controlMode = ControlMode.Stopped;

    /** The current setpoint. In profiled modes this is the next step of the profile, not the goal. */
    private TrapezoidProfile.State setpoint = new TrapezoidProfile.State();

    /** The end state the profiled modes move toward. */
    private TrapezoidProfile.State goal = new TrapezoidProfile.State();

    private final BaseControllerInputsAutoLogged inputs = new BaseControllerInputsAutoLogged();
    private final MotorInputs motorInputs = new MotorInputs();

    /**
     * Position wrapping range: [0] = min, [1] = max (null = no wrapping). In position modes the setpoint is moved
     * to the closest equivalent position (used by the swerve steer).
     */
    private Double[] wrappingMinMax;

    /** Soft limits in mechanism units: [0] = min, [1] = max (null = no limits). */
    private Double[] softLimits;

    /** On the RIO, outputs at or below this value are sent as 0 (set as a duty cycle, compared to volts). */
    private double motorVoltageDeadBand = 0.0;

    /** Feedforward added to every output, given with the last reference (volts). */
    private double arbitraryFeedForward = 0;

    /** The voltage needed to overcome static friction (added in the direction of the error, on the RIO only). */
    private double staticFrictionVolts = 0;

    /**
     * Runs one step of the controller: reads the measurements, applies soft limits, wrapping and the profile,
     * then either sends the setpoint to the motor's own PID (MOTOR) or calculates the PID output and sends it as
     * a voltage (RIO). Called periodically by the motor's Notifier.
     */
    public void runController() {
        double dt = 1 / runHz;

        try {
            measurementLock.lock();
            measurements.update(dt);
        } finally {
            measurementLock.unlock();
        }

        double output;
        ControlMode controlMode;

        try {
            setpointLock.lock();

            controlMode = this.controlMode;

            if (controlMode == ControlMode.Follower || controlMode == ControlMode.Stopped) {
                return;
            }

            if (!controlMode.isPositionControl() && softLimits != null) {
                // Not a position mode: stop pushing further past a soft limit.
                if (measurements.getPosition() >= softLimits[1] && setpoint.position > 0) {
                    setpoint.position = 0;
                } else if (measurements.getPosition() <= softLimits[0] && setpoint.position < 0) {
                    setpoint.position = 0;
                }
            } else {
                setpoint.position = checkSoftLimitForPosition(setpoint.position);

                if (controlMode == ControlMode.ProfiledPosition) {
                    goal.position = checkSoftLimitForPosition(goal.position);
                }
            }

            if (!controlMode.needPID()) {
                setOutput(setpoint.position, controlMode, 0);
                return;
            }

            double measurement = switch (controlMode) {
                case Position, ProfiledPosition -> measurements.getPosition();
                case Velocity, ProfiledVelocity -> measurements.getVelocity();
                default -> 0;
            };

            if (wrappingMinMax != null && controlMode.isPositionControl()) {
                setpoint.position = calculatePositionWrapping(measurement, setpoint.position);

                if (controlMode == ControlMode.ProfiledPosition)
                    goal.position = calculatePositionWrapping(measurement, goal.position);
            }

            if (controlMode.needMotionProfile()) setpoint = profile.calculate(dt, setpoint, goal);

            double feedForward = arbitraryFeedForward + this.feedForward.apply(measurement) * setpoint.position;

            if (location == ControllerLocation.MOTOR) {
                setOutput(setpoint.position * measurements.getGearRatio(), controlMode, feedForward);
                return;
            }

            output = pidController.calculate(measurement, setpoint.position);

            if (pidController.atSetpoint()) {
                output = feedForward;
            } else {
                double staticForce = switch (controlMode) {
                    case Position, ProfiledPosition ->
                            Math.signum(setpoint.position - measurement) * staticFrictionVolts;
                    case Velocity, ProfiledVelocity -> Math.signum(setpoint.position) * staticFrictionVolts;
                    default -> 0;
                };

                output += feedForward + staticForce;
            }

            if (Math.abs(output) <= motorVoltageDeadBand) {
                output = 0;
            }
        } finally {
            setpointLock.unlock();
        }

        setOutput(MathUtil.clamp(output, maxMinOutput[1], maxMinOutput[0]), ControlMode.Voltage, 0);
    }

    /**
     * Moves a position setpoint to the equivalent position closest to the measurement (inside the wrapping range).
     *
     * @param measurement the current position
     * @param setpoint    the requested position
     * @return the wrapped setpoint
     */
    private double calculatePositionWrapping(double measurement, double setpoint) {
        double errorBound = (wrappingMinMax[1] - wrappingMinMax[0]) / 2.0;

        return MathUtil.inputModulus(setpoint - measurement, -errorBound, errorBound) + measurement;
    }

    /**
     * Clamps a position setpoint between the soft limits.
     *
     * @param setpoint the requested position
     * @return the setpoint clamped to the soft limits (unchanged when there are none)
     */
    private double checkSoftLimitForPosition(double setpoint) {
        if (softLimits == null) return setpoint;
        return MathUtil.clamp(setpoint, softLimits[0], softLimits[1]);
    }

    /**
     * Sends an output to the motor hardware.
     *
     * @param output      the output, in the units of the control mode (motor units for MOTOR closed loop)
     * @param controlMode how to interpret the output
     * @param feedForward extra volts to add (closed loop on the motor only)
     */
    protected abstract void setOutput(double output, ControlMode controlMode, double feedForward);

    /**
     * Logs the controller (setpoint, goal, mode, measurements and motor readings) under "Motors/&lt;name&gt;".
     * Also stops the motor while the robot is disabled (followers keep following). Called every robot loop by
     * {@link ControllerMaster}.
     */
    public void update() {
        try {
            setpointLock.lock();

            if (RobotState.isDisabled() && !(this.controlMode == ControlMode.Follower)) {
                controlMode = ControlMode.Stopped;
                stopMotorOutput();
            }

            inputs.controlMode = controlMode.name();
            inputs.setpoint = setpoint.position;
            TrapezoidProfile.State goal = this.goal;

            inputs.goal = goal == null ? 0 : goal.position;
        } finally {
            setpointLock.unlock();
        }

        try {
            measurementLock.lock();

            inputs.position = measurements.getPosition();
            inputs.velocity = measurements.getVelocity();
            inputs.acceleration = measurements.getAcceleration();
        } finally {
            measurementLock.unlock();
        }

        updateInputs(motorInputs);

        motorInputs.fillInputs(inputs);

        Logger.processInputs("Motors/" + name, inputs);
    }

    /**
     * Reads the motor-specific values (current, voltage, temperature...) for logging.
     *
     * @param inputs the readings to fill
     */
    protected abstract void updateInputs(MotorInputs inputs);

    /**
     * Gets the mechanism position.
     *
     * @return the position after the gear ratio (default rotations), from the last controller step
     */
    public double getPosition() {
        try {
            measurementLock.lock();
            return measurements.getPosition();
        } finally {
            measurementLock.unlock();
        }
    }

    /**
     * Gets the mechanism velocity.
     *
     * @return the velocity after the gear ratio (default rotations per second), from the last controller step
     */
    public double getVelocity() {
        try {
            measurementLock.lock();
            return measurements.getVelocity();
        } finally {
            measurementLock.unlock();
        }
    }

    /**
     * Makes this motor copy another motor's output from now on. It then ignores every reference. Can only be
     * undone by restarting the code.
     *
     * @param master the motor to follow (must be the same kind of motor)
     * @param invert true to spin opposite to the master
     * @throws IllegalArgumentException if the master is a different kind of motor
     */
    public void setMotorAsFollower(MarinersController master, boolean invert) {
        if (master.getClass() != this.getClass())
            throw new IllegalArgumentException("cannot set a motor as follower to a different kind of motor");

        try {
            setpointLock.lock();
            controlMode = ControlMode.Follower;
        } finally {
            setpointLock.unlock();
        }

        setMotorFollower(master, invert);
    }

    /**
     * Configures the motor hardware to follow another motor.
     *
     * @param master the motor to follow
     * @param invert true to spin opposite to the master
     */
    protected abstract void setMotorFollower(MarinersController master, boolean invert);

    /**
     * Sets what the motor should do, with an extra feedforward.
     * Ignored (and the motor is stopped) while the robot is disabled, and ignored for followers.
     *
     * @param setpoint             the target, in the units of the control mode (for profiled modes: the goal)
     * @param controlMode          how to reach the target
     * @param arbitraryFeedForward volts added to the output on every step
     * @throws NullPointerException if a closed-loop mode is used without PID gains, or a profiled mode without a
     *                              profile
     */
    public void setReference(double setpoint, ControlMode controlMode, double arbitraryFeedForward) {
        Objects.requireNonNull(controlMode, "Control mode cannot be null");

        if (controlMode.needPID()) Objects.requireNonNull(pidController, "PID control on mode requires pid gains");

        if (controlMode.needMotionProfile())
            Objects.requireNonNull(profile, "Profiled control mode requires a profile");

        try {
            setpointLock.lock();

            if (RobotState.isDisabled()) {
                if (this.controlMode != ControlMode.Stopped) {
                    stopMotorOutput();
                    this.controlMode = ControlMode.Stopped;
                }
                return;
            }

            if (controlMode == ControlMode.Follower) {
                DriverStation.reportError("cannot set reference to a follower motor", true);
                return;
            }

            this.controlMode = controlMode;
            this.arbitraryFeedForward = arbitraryFeedForward;

            switch (controlMode) {
                case Voltage -> this.setpoint.position = MathUtil.clamp(setpoint, maxMinOutput[1], maxMinOutput[0]);
                case DutyCycle ->
                        this.setpoint.position = MathUtil.clamp(setpoint, maxMinOutput[1] / 12, maxMinOutput[0] / 12);
                case Position, Velocity -> this.setpoint.position = setpoint;
                case ProfiledPosition, ProfiledVelocity -> this.goal.position = setpoint;
                default -> stopMotorOutput();
            }
        } finally {
            setpointLock.unlock();
        }
    }

    /**
     * Sets what the motor should do (no extra feedforward).
     * Ignored (and the motor is stopped) while the robot is disabled, and ignored for followers.
     *
     * @param setpoint    the target, in the units of the control mode (for profiled modes: the goal)
     * @param controlMode how to reach the target
     * @throws NullPointerException if a closed-loop mode is used without PID gains, or a profiled mode without a
     *                              profile
     */
    public void setReference(double setpoint, ControlMode controlMode) {
        Objects.requireNonNull(controlMode, "Control mode cannot be null");

        if (controlMode.needPID()) Objects.requireNonNull(pidController, "PID control on mode requires pid gains");

        if (controlMode.needMotionProfile())
            Objects.requireNonNull(profile, "Profiled control mode requires a profile");

        try {
            setpointLock.lock();

            if (RobotState.isDisabled()) {
                if (this.controlMode != ControlMode.Stopped) {
                    stopMotorOutput();
                    this.controlMode = ControlMode.Stopped;
                }
                return;
            }

            if (controlMode == ControlMode.Follower) {
                DriverStation.reportError("cannot set reference to a follower motor", true);
                return;
            }

            this.controlMode = controlMode;
            this.arbitraryFeedForward = 0;

            switch (controlMode) {
                case Voltage -> this.setpoint.position = MathUtil.clamp(setpoint, maxMinOutput[1], maxMinOutput[0]);
                case DutyCycle ->
                        this.setpoint.position = MathUtil.clamp(setpoint, maxMinOutput[1] / 12, maxMinOutput[0] / 12);
                case Position, Velocity -> this.setpoint.position = setpoint;
                case ProfiledPosition, ProfiledVelocity -> this.goal.position = setpoint;
                default -> stopMotorOutput();
            }
        } finally {
            setpointLock.unlock();
        }
    }

    /** Stops the motor (no output, no control) until a new reference is set. */
    public void stopMotor() {
        try {
            setpointLock.lock();
            controlMode = ControlMode.Stopped;
        } finally {
            setpointLock.unlock();
        }
        stopMotorOutput();
    }

    /**
     * Sets what the motor does when it has no output.
     *
     * @param brake true to brake, false to coast
     */
    public abstract void setMotorIdleMode(boolean brake);

    /** Sets the motor hardware output to 0 right away. */
    protected abstract void stopMotorOutput();

    /**
     * Runs the motor open loop at a voltage (same as setReference(voltage, Voltage)).
     *
     * @param voltage the output in volts (clamped to the max / min output)
     */
    public void setVoltage(double voltage) {
        setReference(voltage, ControlMode.Voltage);
    }

    /**
     * Runs the motor open loop at a duty cycle (same as setReference(dutyCycle, DutyCycle)).
     *
     * @param dutyCycle the output from -1 to 1 (clamped to the max / min output divided by 12)
     */
    public void setDutyCycle(double dutyCycle) {
        setReference(dutyCycle, ControlMode.DutyCycle);
    }

    /**
     * Sets the PID gains (on the RIO and on the motor) and a constant feedforward of gains.getF() per setpoint unit.
     *
     * @param gains the PID gains, in volts per mechanism unit
     * @throws NullPointerException if gains is null
     */
    public void setPIDF(PIDFGains gains) {
        Objects.requireNonNull(gains, "Gains cannot be null");

        pidController = gains.createPIDController();
        setPIDFMotor(gains);

        feedForward = (measurement) -> gains.getF();
    }

    /**
     * Sends PID gains to the motor controller's own PID.
     *
     * @param gains the PID gains, in volts per mechanism unit
     */
    protected abstract void setPIDFMotor(PIDFGains gains);

    /**
     * Sets the motor's current limits.
     *
     * @param currentLimit     the limit the motor tries to stay under (amps)
     * @param currentThreshold the second limit (amps); what it means depends on the motor (see the subclass)
     */
    public abstract void setCurrentLimits(int currentLimit, int currentThreshold);

    /**
     * Turns on position wrapping: a position setpoint is moved to the equivalent position closest to the
     * measurement (for example with a range of 0 to 1, 1.5 is the same as 0.5). Only for mechanisms that can spin
     * forever, like a swerve steer. Never use it on something with a limited range (elevator, turret).
     *
     * @param minMax [min, max] of the range, or null to turn wrapping off
     * @throws IllegalArgumentException if the array doesn't have exactly 2 elements
     */
    public void enablePositionWrapping(Double[] minMax) {
        if (minMax != null && minMax.length != 2) {
            throw new IllegalArgumentException("minMax must have exactly 2 elements");
        }

        wrappingMinMax = minMax;
    }

    /**
     * Turns on position wrapping (see {@link #enablePositionWrapping(Double[])}).
     *
     * @param minimum the start of the range
     * @param maximum the end of the range
     */
    public void enablePositionWrapping(double minimum, double maximum) {
        enablePositionWrapping(new Double[]{minimum, maximum});
    }

    /**
     * Sets RIO-side soft limits. In position modes the setpoint is clamped between them; in the other modes the
     * output is cut when pushing further past a limit.
     *
     * @param limits [min, max] in mechanism units, or null to remove the limits
     * @throws IllegalArgumentException if the array doesn't have exactly 2 elements or min is above max
     */
    public void enableSoftLimits(Double[] limits) {
        if (limits != null && limits.length != 2) {
            throw new IllegalArgumentException("limits must have exactly 2 elements");
        }

        if (limits != null && limits[0] > limits[1]) {
            throw new IllegalArgumentException("min limit must be less than max limit");
        }

        softLimits = limits;
    }

    /**
     * Sets RIO-side soft limits (see {@link #enableSoftLimits(Double[])}).
     *
     * @param min the lowest allowed position (mechanism units)
     * @param max the highest allowed position (mechanism units)
     */
    public void enableSoftLimits(double min, double max) {
        enableSoftLimits(new Double[]{min, max});
    }

    /** Removes the RIO-side soft limits. */
    public void disableSoftLimits() {
        enableSoftLimits(null);
    }

    /**
     * Reports an error to the Driver Station and queues a dashboard error alert for it (see {@link #publishAlerts()}).
     *
     * @param message what failed (for example "Error setting current limits")
     * @param error   the error code
     */
    protected void reportError(String message, String error) {
        String send = message + " for " + name + " motor with errorCode: " + error;

        DriverStation.reportError(send, false);
        pendingAlerts.add(new PendingAlert(send, Alert.AlertType.kError));
    }

    /**
     * Reports a warning to the Driver Station and queues a dashboard warning alert for it (see
     * {@link #publishAlerts()}).
     *
     * @param message the warning
     */
    protected void reportWarning(@SuppressWarnings("SameParameterValue") String message) {
        String send = message + " for " + name;

        DriverStation.reportWarning(send, false);
        pendingAlerts.add(new PendingAlert(send, Alert.AlertType.kWarning));
    }

    /**
     * Shows the errors and warnings reported since the last call as dashboard alerts. Each different message gets
     * one alert, which stays on until the code restarts (so a short CAN glitch is still visible afterwards).
     * Called every loop by {@link ControllerMaster#periodic()}, on the main thread, because WPILib alerts are not
     * thread-safe.
     */
    static void publishAlerts() {
        PendingAlert pending;
        while ((pending = pendingAlerts.poll()) != null) {
            Alert.AlertType type = pending.type();
            shownAlerts.computeIfAbsent(pending.text(), text -> new Alert(text, type)).set(true);
        }
    }

    /**
     * Sets the static-friction voltage, added in the direction of the error (closed loop on the RIO only).
     *
     * @param feedForward the volts needed to start moving (positive)
     */
    public void setStaticFeedForward(double feedForward) {
        this.staticFrictionVolts = feedForward;
    }

    /**
     * Sets a constant feedforward that is multiplied by the setpoint (replaces the one from the PID gains).
     *
     * @param kF volts per setpoint unit
     * @throws IllegalArgumentException if kF is negative
     */
    public void setFeedForward(double kF) {
        if (kF < 0) throw new IllegalArgumentException("feed forward should be greater then zero");

        feedForward = (measurement) -> kF;
    }

    /**
     * Replaces the measurements (for example to read an external encoder).
     *
     * @param measurements the new position / velocity / acceleration source
     * @throws NullPointerException if measurements is null
     */
    public void setMeasurements(MarinersMeasurements measurements) {
        Objects.requireNonNull(measurements, "Measurements cannot be null");

        this.measurements = measurements;
    }

    /**
     * Gets the measurements (for example to change the gear ratio).
     *
     * @return the current measurements object
     */
    public MarinersMeasurements getMeasurements() {
        return measurements;
    }

    /**
     * Sets the output limits on the RIO and on the motor.
     *
     * @param max the highest output in volts
     * @param min the lowest output in volts (its sign is ignored on the RIO; it is always used as a negative limit)
     */
    public void setMaxMinOutput(double max, double min) {
        this.maxMinOutput = new double[]{max, -Math.abs(min)};
        setMaxMinOutputMotor(max, min);
    }

    /**
     * Sends output limits to the motor controller.
     *
     * @param max the highest output in volts
     * @param min the lowest output in volts
     */
    protected abstract void setMaxMinOutputMotor(double max, double min);

    /**
     * Sets the motion profile for the profiled modes.
     *
     * @param constraints the max velocity and acceleration (for ProfiledVelocity: max acceleration and jerk)
     * @throws NullPointerException if constraints is null
     */
    public void setProfile(TrapezoidProfile.Constraints constraints) {
        Objects.requireNonNull(constraints, "Constraints cannot be null");

        profile = new TrapezoidProfile(constraints);
    }

    /**
     * Sets the deadband: outputs this small are sent as 0 (on the RIO and, where supported, on the motor).
     *
     * @param deadBand the deadband as a duty cycle (0 to 1)
     */
    public void setMotorDeadBandDutyCycle(double deadBand) {
        motorVoltageDeadBand = deadBand;
        setMotorDeadBandDutyCycleMotor(deadBand);
    }

    /**
     * Sends the deadband to the motor controller.
     *
     * @param deadBand the deadband as a duty cycle (0 to 1)
     */
    protected abstract void setMotorDeadBandDutyCycleMotor(double deadBand);

    /**
     * Sets the deadband in volts (converted to a duty cycle, 12 V = 1).
     *
     * @param deadBand the deadband in volts
     */
    public void setMotorDeadBandVoltage(double deadBand) {
        setMotorDeadBandDutyCycle(deadBand / 12);
    }

    /**
     * Sets the motor direction.
     *
     * @param inverted true for counter-clockwise positive, false for clockwise positive
     */
    public abstract void setMotorInverted(boolean inverted);

    /** Sets the motor's built-in encoder to 0 (only matters if the measurements come from that encoder). */
    public abstract void resetMotorEncoder();

    /**
     * Gets how often this motor's controller runs.
     *
     * @return the rate in Hz (the {@link ControllerMaster} default unless {@link #setRunHz(double)} changed it)
     */
    public double getRunHz() {
        return runHz;
    }

    /**
     * Gives this motor its own controller rate instead of the global default in {@link ControllerMaster}. Restarts
     * the motor's Notifier at the new rate and changes the motor-side rates that follow it (on a TalonFX the
     * position, velocity and acceleration signals; on a Spark the control frame). Call it right after creating the
     * motor, before anything that copies the rate (for example the swerve CANcoder's update rate).
     *
     * @param hz how many times per second to run (a higher rate reacts faster but uses more CAN bus and RIO time)
     * @throws IllegalArgumentException if hz is not a positive number
     */
    public void setRunHz(double hz) {
        if (!(hz > 0) || Double.isInfinite(hz)) {
            throw new IllegalArgumentException("Run rate must be a positive number of Hz, got " + hz);
        }

        runHz = hz;
        ControllerMaster.getInstance().setControllerHz(this, hz);
        setRunHzMotor(hz);
    }

    /**
     * Changes the motor-side rates that follow the controller rate (see {@link #setRunHz(double)}).
     *
     * @param hz the new controller rate (Hz)
     */
    protected abstract void setRunHzMotor(double hz);

    /**
     * Creates the controller (no PID, no profile) and starts its Notifier through {@link ControllerMaster}.
     *
     * @param name     the motor name, used in log keys ("Motors/&lt;name&gt;")
     * @param location where closed-loop control is calculated
     * @throws NullPointerException     if name or location is null
     * @throws IllegalArgumentException if name is blank
     */
    protected MarinersController(String name, ControllerLocation location) {
        Objects.requireNonNull(name, "Name cannot be null");

        if (name.isBlank()) {
            throw new IllegalArgumentException("Name cannot be blank");
        }

        Objects.requireNonNull(location, "Location cannot be null");

        this.name = name;
        this.location = location;

        this.runHz = ControllerMaster.getInstance().addController(this, location);
    }
}
