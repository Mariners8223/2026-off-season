package frc.robot.subsystems.DriveTrain.SwerveModules;

import static frc.robot.Constants.ROBOT_TYPE;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.Constants;

/** One swerve module. Picks the real, simulated or replay hardware layer. */
public class SwerveModule {

    /** The modules, in the order used everywhere (kinematics, constants, arrays). */
    public enum ModuleName {
        Front_Left,
        Front_Right,
        Back_Left,
        Back_Right
    }

    private final String moduleName;
    private final SwerveModuleIO io;
    private final SwerveModuleIOInputsAutoLogged inputs = new SwerveModuleIOInputsAutoLogged();

    /**
     * Creates the module: real hardware on the robot, a simulation in sim, or nothing in replay.
     *
     * @param name which module
     */
    public SwerveModule(ModuleName name) {
        this.moduleName = name.toString();

        if (RobotBase.isReal()) {
            io = new SwerveModuleIODevBot(name);
        } else {
            io = ROBOT_TYPE == Constants.RobotType.REPLAY
                    ? new SwerveModuleIOSim.SwerveModuleIOReplay()
                    : new SwerveModuleIOSim(name);
        }
    }

    /**
     * Reads and logs the module's sensors. Call once per loop, before {@link #getCurrentState()}.
     *
     * @return the drive distance (meters) and angle, for odometry
     */
    public SwerveModulePosition modulePeriodic() {
        io.updateInputs(inputs);

        Logger.processInputs("SwerveModule/" + moduleName, inputs);

        return new SwerveModulePosition(inputs.drivePositionMeters, inputs.currentState.angle);
    }

    /**
     * Drives the module: picks the shorter way to turn (may flip the speed), scales the speed by how far the wheel
     * still has to turn (cosine), then sends the speed and angle.
     *
     * @param targetState the wanted speed and angle (changed in place)
     * @return the state actually sent
     */
    public SwerveModuleState run(SwerveModuleState targetState) {
        targetState.optimize(inputs.currentState.angle);

        targetState.cosineScale(inputs.currentState.angle);

        io.setDriveMotorReference(targetState.speedMetersPerSecond);
        io.setSteerMotorReference(targetState.angle.getRotations());

        return targetState;
    }

    /**
     * Drives the module with an acceleration feedforward (PathPlanner). Same as {@link #run(SwerveModuleState)};
     * the acceleration is flipped and cosine-scaled together with the speed.
     *
     * @param targetState  the wanted speed and angle (changed in place)
     * @param acceleration the wanted wheel acceleration (meters per second squared)
     * @return the state actually sent
     */
    public SwerveModuleState run(SwerveModuleState targetState, double acceleration) {
        double inputtedVelocity = targetState.speedMetersPerSecond;

        targetState.optimize(inputs.currentState.angle);

        if (Math.signum(inputtedVelocity) != Math.signum(targetState.speedMetersPerSecond)) {
            acceleration = -acceleration;
        }

        double cosineValue = targetState.angle.minus(inputs.currentState.angle).getCos();

        targetState.speedMetersPerSecond *= cosineValue;
        acceleration *= cosineValue;

        io.setDriveMotorReference(targetState.speedMetersPerSecond, acceleration);
        io.setSteerMotorReference(targetState.angle.getRotations());

        return targetState;
    }

    /**
     * Gets the module's measured state.
     *
     * @return the speed (meters per second) and angle from the last {@link #modulePeriodic()}
     */
    public SwerveModuleState getCurrentState() {
        return inputs.currentState;
    }

    /**
     * Sets brake or coast on both motors.
     *
     * @param isBrakeMode true for brake, false for coast
     */
    public void setIdleMode(boolean isBrakeMode) {
        io.setIdleMode(isBrakeMode);
    }

    /** Sets the drive distance to 0. */
    public void resetDriveEncoder() {
        io.resetDriveEncoder();
    }
}
