package frc.robot.subsystems.DriveTrain.SwerveModules;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.DriverStation;
import frc.util.MarinersController.MarinersController;
import frc.util.MarinersController.MarinersSimMotor;

/** A simulated swerve module (Kraken X60 drive, NEO steer), using the real module's gains. */
public class SwerveModuleIOSim extends SwerveModuleIO {
    private final MarinersController driveMotor;
    private final MarinersController steerMotor;

    /** Drive acceleration feedforward (volts per meter per second squared). */
    private final double driveKa;

    /**
     * Creates the simulated motors.
     *
     * @param name which module (picks its {@link DevBotConstants})
     */
    public SwerveModuleIOSim(SwerveModule.ModuleName name) {
        DevBotConstants constants = DevBotConstants.values()[name.ordinal()];

        DCMotor driveMotorModel = DCMotor.getKrakenX60(1);
        DCMotor steerMotorModel = DCMotor.getNEO(1);

        driveKa = constants.driveKa;

        driveMotor = new MarinersSimMotor(name.name() + " Drive Motor", driveMotorModel,
                constants.driveKv * DevBotConstants.WHEEL_RADIUS_METERS,
                constants.driveKa * DevBotConstants.WHEEL_RADIUS_METERS,
                DevBotConstants.DRIVE_GEAR_RATIO, 1 / DevBotConstants.WHEEL_CIRCUMFERENCE_METERS);

        driveMotor.setPIDF(constants.driveMotorPid);

        driveMotor.setStaticFeedForward(constants.driveKs);

        driveMotor.setFeedForward(constants.driveKv);

        steerMotor = new MarinersSimMotor(name.name() + " Steer Motor", steerMotorModel,
                constants.steerKv / (Math.PI * 2), constants.steerKa / (Math.PI * 2),
                DevBotConstants.STEER_GEAR_RATIO, 1);

        steerMotor.setPIDF(constants.steerMotorPid);

        steerMotor.enablePositionWrapping(-0.5, 0.5);
    }

    @Override
    public void updateInputs(SwerveModuleIOInputsAutoLogged inputs) {
        inputs.currentState.speedMetersPerSecond = driveMotor.getVelocity();

        inputs.currentState.angle = Rotation2d.fromRotations(steerMotor.getPosition());

        inputs.drivePositionMeters = driveMotor.getPosition();
    }

    @Override
    public void setDriveMotorReference(double reference) {
        driveMotor.setReference(reference, MarinersController.ControlMode.Velocity);
    }

    @Override
    public void setDriveMotorReference(double reference, double accelerationFeedForward) {
        driveMotor.setReference(reference, MarinersController.ControlMode.Velocity, accelerationFeedForward * driveKa);
    }

    @Override
    public void setSteerMotorReference(double reference) {
        steerMotor.setReference(reference, MarinersController.ControlMode.Position);
    }

    /**
     * Simulated motors have no idle mode: only prints a warning.
     *
     * @param isBrakeMode ignored
     */
    @Override
    public void setIdleMode(boolean isBrakeMode) {
        DriverStation.reportWarning("dummy this is a simulation", false);
    }

    @Override
    public void resetDriveEncoder() {
        driveMotor.resetMotorEncoder();
    }

    /** Used in log replay: does nothing, the inputs come from the log. */
    public static class SwerveModuleIOReplay extends SwerveModuleIO {
        @Override
        public void updateInputs(SwerveModuleIOInputsAutoLogged inputs) {}

        @Override
        public void setDriveMotorReference(double reference) {}

        @Override
        public void setDriveMotorReference(double reference, double accelerationFeedForward) {}

        @Override
        public void setSteerMotorReference(double reference) {}

        @Override
        public void setIdleMode(boolean isBrakeMode) {}

        @Override
        public void resetDriveEncoder() {}
    }
}
