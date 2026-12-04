package frc.util.FastGyros;

import java.util.function.Supplier;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.util.sendable.SendableBuilder;

/**
 * A simulated gyro: the heading is integrated from the wheel odometry twist and the acceleration is the change
 * in chassis speed every 0.02 s. Pitch and roll are always 0.
 */
public class SimGyroIO extends GyroIO {

    private final Supplier<Twist2d> twistSupplier;
    private final Supplier<ChassisSpeeds> chassisSpeedsSupplier;

    private double previousVelocityX = 0;
    private double previousVelocityY = 0;

    /**
     * Creates the simulated gyro.
     *
     * @param twistSupplier         how far the robot moved since the last loop (from the module deltas)
     * @param chassisSpeedsSupplier the current robot-relative chassis speeds
     */
    public SimGyroIO(Supplier<Twist2d> twistSupplier, Supplier<ChassisSpeeds> chassisSpeedsSupplier) {
        this.twistSupplier = twistSupplier;
        this.chassisSpeedsSupplier = chassisSpeedsSupplier;
    }

    /** Integrates the heading and calculates the acceleration and yaw rate from the last loop. */
    @Override
    public void updateInputs() {
        Twist2d twist = twistSupplier.get();
        ChassisSpeeds chassisSpeeds = chassisSpeedsSupplier.get();

        inputs.angle = Rotation2d.fromRadians(twist.dtheta + inputs.angle.getRadians());
        inputs.yaw = -inputs.angle.getDegrees();

        inputs.accelerationX = (chassisSpeeds.vxMetersPerSecond - previousVelocityX) / 0.02;
        inputs.accelerationY = (chassisSpeeds.vyMetersPerSecond - previousVelocityY) / 0.02;

        previousVelocityX = chassisSpeeds.vxMetersPerSecond;
        previousVelocityY = chassisSpeeds.vyMetersPerSecond;

        // GyroIO promises degrees per second with right positive.
        inputs.yawRate = -Math.toDegrees(twist.dtheta / 0.02);
    }

    @Override
    public Rotation2d getRotation2d() {
        return inputs.angle;
    }

    @Override
    public double getYaw() {
        return inputs.yaw;
    }

    @Override
    public double getYawRate() {
        return inputs.yawRate;
    }

    @Override
    public double getPitch() {
        return 0;
    }

    @Override
    public double getRoll() {
        return 0;
    }

    @Override
    public double getAccelerationX() {
        return inputs.accelerationX;
    }

    @Override
    public double getAccelerationY() {
        return inputs.accelerationY;
    }

    /**
     * Sets the simulated heading.
     *
     * @param newAngle the heading to report from now on
     */
    @Override
    public void reset(Rotation2d newAngle) {
        inputs.angle = newAngle;
    }

    /**
     * Shows the simulated gyro on the dashboard as a "Gyro" widget.
     *
     * @param builder the dashboard builder
     */
    @Override
    public void initSendable(SendableBuilder builder) {
        builder.setSmartDashboardType("Gyro");
        builder.addDoubleProperty("angle", this::getYaw, null);
    }
}
