package frc.robot.subsystems.DriveTrain.SwerveModules;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.signals.MagnetHealthValue;

import edu.wpi.first.math.geometry.Rotation2d;
import frc.util.MarinersController.MarinersController;
import frc.util.MarinersController.MarinersMeasurementsCTRE;
import frc.util.MarinersController.MarinersSparkBase;
import frc.util.MarinersController.MarinersTalonFX;

/**
 * A real swerve module: TalonFX drive (PID on the motor, measured in meters), Spark Max steer (PID on the RIO,
 * measured by the CANcoder in rotations).
 */
public class SwerveModuleIODevBot extends SwerveModuleIO {
    private final MarinersController driveMotor;
    private final MarinersController steerMotor;
    private final CANcoder absEncoder;

    /** Drive acceleration feedforward (volts per meter per second squared). */
    private final double driveKa;

    /**
     * Creates and configures the module's motors and encoder.
     *
     * @param name which module (picks its {@link DevBotConstants})
     */
    public SwerveModuleIODevBot(SwerveModule.ModuleName name) {
        DevBotConstants constants = DevBotConstants.values()[name.ordinal()];

        this.driveKa = constants.driveKa;

        driveMotor = new MarinersTalonFX(
                "Drivebase/" + name.name() + " Drive Motor",
                MarinersController.ControllerLocation.MOTOR,
                constants.driveMotorId,
                constants.driveMotorPid,
                DevBotConstants.DRIVE_GEAR_RATIO / DevBotConstants.WHEEL_CIRCUMFERENCE_METERS);

        driveMotor.setFeedForward(constants.driveKv);

        driveMotor.setMotorInverted(constants.isDriveInverted);

        driveMotor.setCurrentLimits(DevBotConstants.DRIVE_MOTOR_CURRENT_LIMIT,
                DevBotConstants.DRIVE_MOTOR_CURRENT_THRESHOLD);

        driveMotor.setMotorDeadBandVoltage(constants.driveKs);

        driveMotor.setProfile(DevBotConstants.DRIVE_CONSTRAINTS);

        steerMotor = new MarinersSparkBase(
                "Drivebase/" + name.name() + " Steer Motor",
                MarinersController.ControllerLocation.RIO,
                constants.steerMotorId,
                true,
                MarinersSparkBase.MotorType.SPARK_MAX,
                constants.steerMotorPid);

        steerMotor.setMotorInverted(constants.isSteerInverted);

        steerMotor.setMotorDeadBandVoltage(constants.steerKs);

        steerMotor.enablePositionWrapping(-0.5, 0.5);

        steerMotor.setProfile(DevBotConstants.STEER_CONSTRAINTS);

        steerMotor.setCurrentLimits(30, 40);

        absEncoder = configCANCoder(constants.absoluteEncoderId, constants.absoluteZeroOffset, (int) steerMotor.getRunHz());

        steerMotor.setMeasurements(new MarinersMeasurementsCTRE(
                absEncoder.getPosition(),
                absEncoder.getVelocity(),
                1
        ));
    }

    @Override
    public void updateInputs(SwerveModuleIOInputsAutoLogged inputs) {
        inputs.currentState.angle = Rotation2d.fromRotations(steerMotor.getPosition());
        inputs.currentState.speedMetersPerSecond = driveMotor.getVelocity();

        inputs.drivePositionMeters = driveMotor.getPosition();

        MagnetHealthValue value = absEncoder.getMagnetHealth().getValue();

        inputs.magentHleath = value.name();
    }

    @Override
    public void setDriveMotorReference(double reference) {
        driveMotor.setReference(reference, MarinersController.ControlMode.Velocity);
    }

    @Override
    public void setDriveMotorReference(double reference, double acceleration) {
        driveMotor.setReference(reference, MarinersController.ControlMode.Velocity, acceleration * driveKa);
    }

    @Override
    public void setSteerMotorReference(double reference) {
        steerMotor.setReference(reference, MarinersController.ControlMode.Position);
    }

    @Override
    public void setIdleMode(boolean isBrakeMode) {
        driveMotor.setMotorIdleMode(isBrakeMode);
        steerMotor.setMotorIdleMode(isBrakeMode);
    }

    @Override
    public void resetDriveEncoder() {
        driveMotor.resetMotorEncoder();
    }
}
