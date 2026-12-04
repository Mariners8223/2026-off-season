package frc.robot.subsystems.DriveTrain.SwerveModules;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import org.littletonrobotics.junction.AutoLog;

import edu.wpi.first.math.kinematics.SwerveModuleState;

/** Hardware layer of one swerve module (drive motor, steer motor and absolute encoder). */
public abstract class SwerveModuleIO {
    /** Logged under "SwerveModule/&lt;module name&gt;". */
    @AutoLog
    static class SwerveModuleIOInputs {
        /** Wheel speed (meters per second) and angle. */
        public SwerveModuleState currentState = new SwerveModuleState();

        public double drivePositionMeters = 0.0;

        /** The CANcoder magnet health (real robot only). */
        public String magentHleath;
    }

    /**
     * Reads the sensors.
     *
     * @param inputs the inputs to fill
     */
    abstract void updateInputs(SwerveModuleIOInputsAutoLogged inputs);

    /**
     * Runs the drive motor at a speed.
     *
     * @param reference the target wheel speed (meters per second)
     */
    public abstract void setDriveMotorReference(double reference);

    /**
     * Runs the drive motor at a speed, with an acceleration feedforward.
     *
     * @param reference               the target wheel speed (meters per second)
     * @param accelerationFeedForward the target wheel acceleration (meters per second squared), multiplied by kA
     */
    public abstract void setDriveMotorReference(double reference, double accelerationFeedForward);

    /**
     * Points the module.
     *
     * @param reference the target angle (rotations)
     */
    public abstract void setSteerMotorReference(double reference);

    /**
     * Sets brake or coast on both motors.
     *
     * @param isBrakeMode true for brake, false for coast
     */
    abstract void setIdleMode(boolean isBrakeMode);

    /** Sets the drive distance to 0. */
    abstract void resetDriveEncoder();

    /**
     * Creates and configures a CANcoder: counter-clockwise positive, readings from -0.5 to 0.5 rotations, offset so
     * 0 is the module pointing forward.
     *
     * @param absEncoderID              the CAN id
     * @param absoluteEncoderZeroOffset the reading (rotations) when the module points forward
     * @param updateRate                position, velocity and magnet-health update rate (Hz)
     * @return the configured CANcoder
     */
    protected CANcoder configCANCoder(int absEncoderID, double absoluteEncoderZeroOffset, int updateRate) {
        CANcoder canCoder = new CANcoder(absEncoderID);

        CANcoderConfiguration config = new CANcoderConfiguration();
        canCoder.getConfigurator().apply(config);

        config.FutureProofConfigs = true;

        config.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5;

        config.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;
        config.MagnetSensor.MagnetOffset = -absoluteEncoderZeroOffset;

        canCoder.getConfigurator().apply(config);

        canCoder.getPosition().setUpdateFrequency(updateRate);
        canCoder.getVelocity().setUpdateFrequency(updateRate);
        canCoder.getMagnetHealth().setUpdateFrequency(updateRate);

        canCoder.optimizeBusUtilization();

        return canCoder;
    }
}
