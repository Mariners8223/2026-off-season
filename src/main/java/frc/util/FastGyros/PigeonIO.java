package frc.util.FastGyros;

import java.util.LinkedList;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MountPoseConfigs;
import com.ctre.phoenix6.hardware.Pigeon2;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.DriverStation;

/** A CTRE Pigeon 2 gyro. All its signals are refreshed together once per loop. */
public class PigeonIO extends GyroIO {

    /** The Pigeon reports acceleration in g; GyroIO promises m/s^2. */
    private static final double G_TO_METERS_PER_SECOND_SQUARED = 9.80665;

    private final Pigeon2 pigeon;
    private final BaseStatusSignal[] signals;

    private final StatusSignal<Angle> yaw;
    private final StatusSignal<Angle> pitch;
    private final StatusSignal<Angle> roll;
    private final StatusSignal<LinearAcceleration> accelerationX;
    private final StatusSignal<LinearAcceleration> accelerationY;
    private final StatusSignal<AngularVelocity> yawRate;

    /**
     * Creates the Pigeon, tells it how it is mounted and sets how often each signal is sent on the CAN bus.
     * Yaw, yaw rate and acceleration are sent at 100 Hz (fresh heading for odometry and vision, short collision
     * spikes are caught); pitch and roll at 50 Hz (only used for filtering). Everything else is turned off.
     *
     * @param canID        the Pigeon's CAN ID
     * @param mountRollDeg how far the Pigeon is rolled on the robot (180 = upside down). The Pigeon removes it, so
     *                     pitch and roll read about 0 on a flat floor. Yaw is measured around the world's vertical
     *                     axis, so it is the same either way.
     */
    public PigeonIO(int canID, double mountRollDeg) {
        pigeon = new Pigeon2(canID);

        StatusCode error = pigeon.getConfigurator().apply(new MountPoseConfigs().withMountPoseRoll(mountRollDeg));
        if (!error.isOK()) {
            DriverStation.reportWarning("Pigeon " + canID + ": could not set the mount pose (" + error.name()
                    + "), pitch and roll may be off by the mount angle", false);
        }

        yaw = pigeon.getYaw();
        pitch = pigeon.getPitch();
        roll = pigeon.getRoll();
        accelerationX = pigeon.getAccelerationX();
        accelerationY = pigeon.getAccelerationY();
        yawRate = pigeon.getAngularVelocityZWorld();

        yaw.setUpdateFrequency(100);
        pitch.setUpdateFrequency(50);
        roll.setUpdateFrequency(50);
        accelerationX.setUpdateFrequency(100);
        accelerationY.setUpdateFrequency(100);
        yawRate.setUpdateFrequency(100);

        pigeon.optimizeBusUtilization();

        LinkedList<BaseStatusSignal> signalList = new LinkedList<>();
        signalList.add(yaw);
        signalList.add(pitch);
        signalList.add(roll);
        signalList.add(accelerationX);
        signalList.add(accelerationY);
        signalList.add(yawRate);

        this.signals = new StatusSignal[signalList.size()];
        signalList.toArray(this.signals);
    }

    /** Refreshes all signals and converts them to GyroIO's units and directions. */
    @Override
    public void updateInputs() {
        BaseStatusSignal.refreshAll(signals);

        inputs.angle = Rotation2d.fromDegrees(this.yaw.getValueAsDouble());
        inputs.yaw = -this.yaw.getValueAsDouble();
        inputs.pitch = this.pitch.getValueAsDouble();
        inputs.roll = this.roll.getValueAsDouble();
        inputs.yawRate = -this.yawRate.getValueAsDouble();
        inputs.accelerationX = this.accelerationX.getValueAsDouble() * G_TO_METERS_PER_SECOND_SQUARED;
        inputs.accelerationY = this.accelerationY.getValueAsDouble() * G_TO_METERS_PER_SECOND_SQUARED;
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
        return inputs.pitch;
    }

    @Override
    public double getRoll() {
        return inputs.roll;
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
     * Writes a new yaw to the Pigeon (a CAN call: the new value shows up a loop later).
     *
     * @param newAngle the heading the Pigeon should report from now on
     */
    @Override
    public void reset(Rotation2d newAngle) {
        pigeon.setYaw(newAngle.getDegrees());
    }

    /**
     * Shows the Pigeon on the dashboard using its own sendable.
     *
     * @param builder the dashboard builder
     */
    @Override
    public void initSendable(SendableBuilder builder) {
        pigeon.initSendable(builder);
    }
}
