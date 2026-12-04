package frc.util.MarinersController;

import java.util.function.Supplier;

/**
 * The position, velocity and acceleration of a mechanism, used by {@link MarinersController}.
 * <p>
 * Each value comes from a supplier and is divided by the gear ratio. Velocity and acceleration can also be
 * calculated from the position (change over the time between updates) when there is no sensor for them.
 */
public class MarinersMeasurements {
    private Supplier<Double> position;
    private Supplier<Double> velocity;
    private Supplier<Double> acceleration;

    /** Values from the last {@link #update(double)}, after the gear ratio. */
    private double currentPosition;
    private double currentVelocity;
    private double currentAcceleration;

    /** Every raw value is divided by this. */
    private double gearRatio;

    /** Seconds between the last two updates (used by the calculated velocity / acceleration). */
    private double dt;

    /**
     * Reads all three suppliers and divides them by the gear ratio. Must be called periodically.
     *
     * @param dt seconds since the previous update
     */
    public void update(double dt) {
        this.dt = dt;

        currentPosition = position.get() / gearRatio;
        currentVelocity = velocity.get() / gearRatio;
        currentAcceleration = acceleration.get() / gearRatio;
    }

    /**
     * Gets the position from the last update.
     *
     * @return the position after the gear ratio
     */
    public double getPosition() {
        return currentPosition;
    }

    /**
     * Gets the velocity from the last update.
     *
     * @return the velocity after the gear ratio
     */
    public double getVelocity() {
        return currentVelocity;
    }

    /**
     * Gets the acceleration from the last update.
     *
     * @return the acceleration after the gear ratio
     */
    public double getAcceleration() {
        return currentAcceleration;
    }

    /**
     * Gets the gear ratio.
     *
     * @return the value every raw measurement is divided by
     */
    public double getGearRatio() {
        return gearRatio;
    }

    /**
     * Sets where the position comes from.
     *
     * @param position the raw position (before the gear ratio)
     */
    public void setPositionSupplier(Supplier<Double> position) {
        this.position = position;
    }

    /**
     * Sets where the velocity comes from.
     *
     * @param velocity the raw velocity (before the gear ratio)
     */
    public void setVelocitySupplier(Supplier<Double> velocity) {
        this.velocity = velocity;
    }

    /**
     * Sets where the acceleration comes from.
     *
     * @param acceleration the raw acceleration (before the gear ratio)
     */
    public void setAccelerationSupplier(Supplier<Double> acceleration) {
        this.acceleration = acceleration;
    }

    /**
     * Sets the gear ratio.
     *
     * @param gearRatio the value every raw measurement is divided by
     */
    public void setGearRatio(double gearRatio) {
        this.gearRatio = gearRatio;
    }

    /**
     * Creates measurements from three sensors.
     *
     * @param position     the raw position (before the gear ratio)
     * @param velocity     the raw velocity (before the gear ratio)
     * @param acceleration the raw acceleration (before the gear ratio)
     * @param gearRatio    the value every raw measurement is divided by
     */
    public MarinersMeasurements(Supplier<Double> position, Supplier<Double> velocity, Supplier<Double> acceleration,
                                double gearRatio) {
        this.gearRatio = gearRatio;

        setPositionSupplier(position);
        setVelocitySupplier(velocity);
        setAccelerationSupplier(acceleration);
    }

    /**
     * Creates measurements from a position sensor only; velocity and acceleration are calculated from it.
     *
     * @param position  the raw position (before the gear ratio)
     * @param gearRatio the value every raw measurement is divided by
     */
    public MarinersMeasurements(Supplier<Double> position, double gearRatio) {
        this.gearRatio = gearRatio;

        setPositionSupplier(position);

        createVelocitySupplier(position);
        createAccelerationSupplier(velocity);
    }

    /**
     * Creates measurements from position and velocity sensors; acceleration is calculated from the velocity.
     *
     * @param position  the raw position (before the gear ratio)
     * @param velocity  the raw velocity (before the gear ratio)
     * @param gearRatio the value every raw measurement is divided by
     */
    public MarinersMeasurements(Supplier<Double> position, Supplier<Double> velocity, double gearRatio) {
        this.gearRatio = gearRatio;

        setPositionSupplier(position);
        setVelocitySupplier(velocity);

        createAccelerationSupplier(velocity);
    }

    /**
     * Sets the velocity supplier to the change in position divided by dt.
     *
     * @param position the raw position supplier
     */
    private void createVelocitySupplier(Supplier<Double> position) {
        double[] lastPosition = {position.get()};

        velocity = () -> {
            double currentPosition = position.get();

            double velocity = (currentPosition - lastPosition[0]) / dt;

            lastPosition[0] = currentPosition;

            return velocity;
        };
    }

    /**
     * Sets the acceleration supplier to the change in velocity divided by dt.
     *
     * @param velocity the raw velocity supplier
     */
    private void createAccelerationSupplier(Supplier<Double> velocity) {
        double[] lastVelocity = {velocity.get()};

        acceleration = () -> {
            double currentVelocity = velocity.get();

            double acceleration = (currentVelocity - lastVelocity[0]) / dt;

            lastVelocity[0] = currentVelocity;

            return acceleration;
        };
    }
}
