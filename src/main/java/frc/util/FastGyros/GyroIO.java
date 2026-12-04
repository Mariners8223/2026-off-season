package frc.util.FastGyros;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.util.sendable.Sendable;

/**
 * A gyro that is read once per loop and logged with AdvantageKit (under "Gyro").
 * Subclasses fill {@link #inputs} in {@link #updateInputs()}; every getter returns the value from the last update.
 */
public abstract class GyroIO implements Sendable {

    protected final GyroIOInputsAutoLogged inputs = new GyroIOInputsAutoLogged();

    @AutoLog
    static class GyroIOInputs {
        public Rotation2d angle = new Rotation2d();
        public double yaw = 0;
        public double pitch = 0;
        public double roll = 0;
        public double yawRate = 0;
        public double accelerationX = 0;
        public double accelerationY = 0;
    }

    /** Reads the gyro and logs the inputs. Call once per loop. */
    public void update() {
        updateInputs();
        Logger.processInputs("Gyro", inputs);
    }

    /** Reads the gyro hardware (or simulation) into {@link #inputs}. */
    protected abstract void updateInputs();

    /**
     * Gets the heading around the z axis.
     *
     * @return the raw gyro rotation (counter-clockwise / left is positive)
     */
    public abstract Rotation2d getRotation2d();

    /**
     * Gets the continuous yaw angle (can go past 360 or below 0).
     *
     * @return the yaw in degrees (clockwise / right is positive)
     */
    public abstract double getYaw();

    /**
     * Gets how fast the yaw angle is changing.
     *
     * @return the yaw rate in degrees per second (clockwise / right is positive)
     */
    public abstract double getYawRate();

    /**
     * Gets the pitch (nose up / down).
     *
     * @return the pitch in degrees, -90 to 90 (up is positive)
     */
    public abstract double getPitch();

    /**
     * Gets the roll (side to side tilt).
     *
     * @return the roll in degrees, -180 to 180 (right is positive)
     */
    public abstract double getRoll();

    /**
     * Gets the forward acceleration measured by the gyro (robot relative, includes gravity when tilted).
     *
     * @return the x acceleration in m/s^2 (forward is positive)
     */
    public abstract double getAccelerationX();

    /**
     * Gets the sideways acceleration measured by the gyro (robot relative, includes gravity when tilted).
     *
     * @return the y acceleration in m/s^2 (left is positive)
     */
    public abstract double getAccelerationY();

    /**
     * Sets the gyro's heading.
     *
     * @param newAngle the heading the gyro should report from now on
     */
    public abstract void reset(Rotation2d newAngle);
}
