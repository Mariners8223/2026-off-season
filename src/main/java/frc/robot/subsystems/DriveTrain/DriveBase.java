package frc.robot.subsystems.DriveTrain;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.controllers.PathFollowingController;
import com.pathplanner.lib.util.DriveFeedforwards;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Robot;
import frc.robot.subsystems.DriveTrain.SwerveModules.DevBotConstants;
import frc.robot.subsystems.DriveTrain.SwerveModules.SwerveModule;
import frc.util.FastGyros.GyroIO;
import frc.util.FastGyros.PigeonIO;
import frc.util.FastGyros.SimGyroIO;

/**
 * The swerve drivetrain: drives the 4 modules, keeps the robot pose (wheel odometry + gyro + vision) and is the
 * PathPlanner drive target.
 * <p>
 * Heading: the gyro is never reset. {@link #reset(Pose2d)} stores the offset in the pose estimator instead, so
 * {@link #getHeading()} (the field heading) is what field-relative driving and vision use. The raw gyro has an
 * unknown offset from the field.
 */
public class DriveBase extends SubsystemBase {
    /** Wheels are never asked to go faster than this (meters per second). */
    private static final double MAX_WHEEL_SPEED = DevBotConstants.MAX_WHEEL_LINEAR_VELOCITY;

    /** {@link #getAngleToPoseFuture} aims from where the robot will be this many seconds from now. */
    private static final double AIM_LOOKAHEAD_SECONDS = 0.04;

    /** Front left, front right, back left, back right. */
    private final SwerveModule[] modules = new SwerveModule[4];

    private final SwerveDriveKinematics driveTrainKinematics =
            new SwerveDriveKinematics(DriveBaseConstants.MODULE_TRANSLATIONS);

    /** How much each module moved since the last loop (used by the simulated gyro). */
    private final SwerveModulePosition[] moduleDeltas = new SwerveModulePosition[]{
            new SwerveModulePosition(), new SwerveModulePosition(),
            new SwerveModulePosition(), new SwerveModulePosition()};

    /** Combines wheel odometry and gyro with the vision measurements. */
    private final SwerveDrivePoseEstimator poseEstimator =
            new SwerveDrivePoseEstimator(driveTrainKinematics, new Rotation2d(), moduleDeltas, new Pose2d());

    private final GyroIO gyro;

    private final DriveBaseInputsAutoLogged inputs = new DriveBaseInputsAutoLogged();

    /** The states last sent to the modules (logged). */
    private SwerveModuleState[] targetStates = new SwerveModuleState[]{
            new SwerveModuleState(), new SwerveModuleState(), new SwerveModuleState(), new SwerveModuleState()};

    /** The pose estimate from the last periodic(). */
    private Pose2d currentPose = new Pose2d();

    /** The last time (FPGA seconds) a collision or a wheel slip was detected. */
    private double lastOdometryUntrustedTime = Double.NEGATIVE_INFINITY;

    /** Module positions from the previous loop. */
    private SwerveModulePosition[] previousPositions = new SwerveModulePosition[]{
            new SwerveModulePosition(), new SwerveModulePosition(),
            new SwerveModulePosition(), new SwerveModulePosition()};

    /** Module positions from this loop. */
    private SwerveModulePosition[] positions = new SwerveModulePosition[]{
            new SwerveModulePosition(), new SwerveModulePosition(),
            new SwerveModulePosition(), new SwerveModulePosition()};

    /** Logged under "DriveBase". */
    @AutoLog
    public static class DriveBaseInputs {
        /** The last requested robot-relative speeds (m/s, m/s, rad/s), logged in the next periodic(). */
        protected double XspeedInput = 0;
        protected double YspeedInput = 0;
        protected double rotationSpeedInput = 0;

        protected SwerveModuleState[] currentStates = new SwerveModuleState[]{
                new SwerveModuleState(), new SwerveModuleState(), new SwerveModuleState(), new SwerveModuleState()};

        /** The name of the command using the drivetrain ("None" if there is none). */
        protected String activeCommand;
    }

    /**
     * Creates the drivetrain: the modules, the gyro (Pigeon on the robot, simulated otherwise) and the PathPlanner
     * AutoBuilder. Starts in brake mode.
     *
     * @throws IllegalArgumentException if the robot is real but ROBOT_TYPE is REPLAY
     */
    public DriveBase() {
        modules[0] = new SwerveModule(SwerveModule.ModuleName.Front_Left);
        modules[1] = new SwerveModule(SwerveModule.ModuleName.Front_Right);
        modules[2] = new SwerveModule(SwerveModule.ModuleName.Back_Left);
        modules[3] = new SwerveModule(SwerveModule.ModuleName.Back_Right);

        if (RobotBase.isReal()) {
            gyro = switch (Constants.ROBOT_TYPE) {
                case DEVELOPMENT, COMPETITION ->
                        new PigeonIO(DriveBaseConstants.PIGEON_ID, DriveBaseConstants.PIGEON_MOUNT_ROLL_DEG);
                case REPLAY -> throw new IllegalArgumentException("Robot cannot be replay if it's real");
            };
            gyro.reset(new Rotation2d());
        } else gyro = new SimGyroIO(() -> driveTrainKinematics.toTwist2d(moduleDeltas), this::getChassisSpeeds);

        for (int i = 0; i < 4; i++) modules[i].resetDriveEncoder();

        SmartDashboard.putData("Gyro", gyro);

        RobotConfig config = DriveBaseConstants.PathPlanner.ROBOT_CONFIG;
        try {
            config = RobotConfig.fromGUISettings();
        } catch (Exception e) {
            e.printStackTrace();
        }

        PathFollowingController pathPlannerPIDController = new PPHolonomicDriveController(
                DriveBaseConstants.PathPlanner.XY_PID.createPIDConstants(),
                DriveBaseConstants.PathPlanner.THETA_PID.createPIDConstants()
        );

        AutoBuilder.configure(
                this::getPose,
                this::reset,
                this::getChassisSpeeds,
                this::drivePP,
                pathPlannerPIDController,
                config,
                () -> DriverStation.getAlliance().isPresent() &&
                        DriverStation.getAlliance().get() == DriverStation.Alliance.Red,
                this);

        setModulesBrakeMode(true);
    }

    /**
     * Creates a command that keeps the position but sets the heading to "facing away from our driver station"
     * (0 for blue, 180 degrees for red). Works while disabled.
     *
     * @return the command
     */
    public Command resetOnlyDirection() {
        return new InstantCommand(() -> {
            Pose2d currentPose = this.getPose();

            if (DriverStation.getAlliance().isPresent() && DriverStation.getAlliance().get() == Alliance.Red)
                currentPose = new Pose2d(currentPose.getX(), currentPose.getY(), new Rotation2d(Math.PI));
            else
                currentPose = new Pose2d(currentPose.getX(), currentPose.getY(), new Rotation2d());

            reset(currentPose);
        }).withName("Reset Only Direction").ignoringDisable(true);
    }

    /**
     * Sets brake or coast on every module.
     *
     * @param isBrake true for brake, false for coast
     */
    public void setModulesBrakeMode(boolean isBrake) {
        for (int i = 0; i < 4; i++) {
            modules[i].setIdleMode(isBrake);
        }
    }

    /**
     * Moves the pose estimate to a new pose. The gyro itself is not reset: the estimator stores the offset, so a bad
     * reset can't break the heading for the rest of the match, and there is no CAN delay. Uses this loop's module
     * positions (reading the modules again would log them twice, which breaks replay).
     *
     * @param newPose the new robot pose on the field
     */
    public void reset(Pose2d newPose) {
        SwerveModulePosition[] currentPositions = new SwerveModulePosition[4];
        for (int i = 0; i < 4; i++) currentPositions[i] = positions[i].copy();

        poseEstimator.resetPosition(gyro.getRotation2d(), currentPositions, newPose);

        currentPose = newPose;
    }

    /**
     * Gets the robot's field heading (gyro + the reset offset + vision corrections). Use this, not the raw gyro,
     * for anything field-relative.
     *
     * @return the heading (counter-clockwise positive, 0 = facing the red alliance wall)
     */
    public Rotation2d getHeading() {
        return currentPose.getRotation();
    }

    /**
     * Gets the turn rate (Vision ignores frames while spinning fast).
     *
     * @return the yaw rate (degrees per second, clockwise positive)
     */
    public double getYawRateDegPerSec() {
        return gyro.getYawRate();
    }

    /**
     * Gets how tilted the robot is (Vision ignores frames while driving over the bump). Should read about 0 on a
     * flat floor ("Vision/Tilt deg"); if not, set the Pigeon's MountPose, or every vision frame is rejected.
     *
     * @return max(|pitch|, |roll|) in degrees
     */
    public double getTiltDeg() {
        return Math.max(Math.abs(gyro.getPitch()), Math.abs(gyro.getRoll()));
    }

    /**
     * Gets the time since the wheel odometry was last known to be wrong (Vision trusts the camera more right after).
     *
     * @return seconds since the last collision or wheel slip (very large if there was none)
     */
    public double getSecondsSinceOdometryUntrusted() {
        return Timer.getFPGATimestamp() - lastOdometryUntrustedTime;
    }

    /**
     * Detects moments when the wheel odometry is probably wrong, and only records the time (nothing is reset).
     * <ol>
     * <li>Collision: the Pigeon's horizontal acceleration goes above COLLISION_THRESHOLD_G. It includes gravity, so
     * tilting on the bump adds a little (about 0.26 g at 15 degrees).</li>
     * <li>Slip: each wheel's velocity minus the part from the robot turning (using the gyro's turn rate, which
     * doesn't slip) should be the same for all 4 wheels. A wheel far from the average is slipping. If all 4 slip
     * the same amount this can't see it.</li>
     * </ol>
     * In simulation the acceleration comes from the wheel speeds, so it may sometimes "detect" collisions. That is
     * harmless (vision is only trusted more for a moment).
     */
    private void updateOdometryTrust() {
        double accelerationG = Math.hypot(gyro.getAccelerationX(), gyro.getAccelerationY()) / 9.80665;
        boolean collision = accelerationG > DriveBaseConstants.OdometryTrust.COLLISION_THRESHOLD_G;

        // getYawRate() is clockwise positive, kinematics needs counter-clockwise positive.
        double omegaRadPerSec = -Math.toRadians(gyro.getYawRate());
        Translation2d[] drivingVelocities = new Translation2d[4];
        Translation2d average = new Translation2d();
        for (int i = 0; i < 4; i++) {
            SwerveModuleState state = inputs.currentStates[i];
            Translation2d wheelVelocity = new Translation2d(state.speedMetersPerSecond, state.angle);

            // The velocity this wheel gets only from the robot turning (omega x r).
            Translation2d r = DriveBaseConstants.MODULE_TRANSLATIONS[i];
            Translation2d fromTurning = new Translation2d(-omegaRadPerSec * r.getY(), omegaRadPerSec * r.getX());

            drivingVelocities[i] = wheelVelocity.minus(fromTurning);
            average = average.plus(drivingVelocities[i].div(4));
        }
        double maxDeviation = 0;
        for (Translation2d v : drivingVelocities) maxDeviation = Math.max(maxDeviation, v.getDistance(average));
        boolean skid = maxDeviation > DriveBaseConstants.OdometryTrust.SKID_THRESHOLD_MPS;

        if (collision || skid) lastOdometryUntrustedTime = Timer.getFPGATimestamp();

        Logger.recordOutput("DriveBase/Odometry Trust/Acceleration G", accelerationG);
        Logger.recordOutput("DriveBase/Odometry Trust/Skid Deviation mps", maxDeviation);
        Logger.recordOutput("DriveBase/Odometry Trust/Collision Detected", collision);
        Logger.recordOutput("DriveBase/Odometry Trust/Skid Detected", skid);
    }

    /**
     * Gets the robot's driving speed and logs it to "DriveBase/velocity".
     *
     * @return the speed over the ground (meters per second)
     */
    public double getVelocity() {
        ChassisSpeeds speed = getChassisSpeeds();

        double totalSpeed = Math.hypot(speed.vxMetersPerSecond, speed.vyMetersPerSecond);

        Logger.recordOutput("DriveBase/velocity", totalSpeed);

        return totalSpeed;
    }

    /**
     * Gets the measured robot-relative speeds.
     *
     * @return the speeds calculated from the module states
     */
    public ChassisSpeeds getChassisSpeeds() {
        return driveTrainKinematics.toChassisSpeeds(inputs.currentStates);
    }

    /**
     * Gets the robot pose.
     *
     * @return the pose estimate from the last loop
     */
    public Pose2d getPose() {
        return currentPose;
    }

    /**
     * Gets the field direction from the robot to a point.
     *
     * @param pose the point on the field (its rotation is ignored)
     * @return the angle of the line from the robot to the point (radians, field frame)
     */
    public double getAngleToPose(Pose2d pose) {
        Rotation2d angleToTarget = new Rotation2d(
                pose.getX() - getPose().getX(),
                pose.getY() - getPose().getY()
        );
        return angleToTarget.getRadians();
    }

    /**
     * Gets the field direction to a point from where the robot will be {@link #AIM_LOOKAHEAD_SECONDS} from now at its
     * current speed, so aiming while driving doesn't lag behind.
     *
     * @param pose the point on the field (its rotation is ignored)
     * @return the angle of the line from the predicted robot position to the point (radians, field frame)
     */
    public double getAngleToPoseFuture(Pose2d pose) {
        // getChassisSpeeds() is robot-relative; rotate it into the field frame before adding it to the field pose.
        ChassisSpeeds speeds = getChassisSpeeds();
        Translation2d fieldVelocity =
                new Translation2d(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond).rotateBy(getHeading());
        Translation2d futurePosition = getPose().getTranslation().plus(fieldVelocity.times(AIM_LOOKAHEAD_SECONDS));

        return pose.getTranslation().minus(futurePosition).getAngle().getRadians();
    }

    /**
     * Adds a vision pose to the pose estimator.
     *
     * @param visionPose the robot pose seen by the camera
     * @param timeStamp  when the frame was taken (FPGA seconds)
     * @param stdDevs    how much to trust it: x, y (meters) and heading (radians) standard deviations
     */
    public void addVisionMeasurement(Pose2d visionPose, double timeStamp, Matrix<N3, N1> stdDevs) {
        poseEstimator.addVisionMeasurement(visionPose, timeStamp, stdDevs);
    }

    /**
     * Sends states to the modules (each module may flip and scale its state, see {@link SwerveModule#run}).
     *
     * @param states front left, front right, back left, back right
     */
    public void setStates(SwerveModuleState[] states) {
        for (int i = 0; i < 4; i++) {
            targetStates[i] = modules[i].run(states[i]);
        }
    }

    /** Stops with the wheels in an X (each wheel points at the robot center), so the robot is hard to push. */
    public void setStatesX() {
        SwerveModuleState[] states = new SwerveModuleState[4];

        for (int i = 0; i < 4; i++) {
            states[i] = new SwerveModuleState(0, DriveBaseConstants.MODULE_TRANSLATIONS[i].getAngle());
        }
        setStates(states);
    }

    /**
     * Drives robot-relative. Wheel speeds are limited to the max wheel speed.
     * With all speeds at 0, the back-left wheel holds the angle it is at instead of the last target angle, so its
     * steer motor, which can stop a bit short (below its static friction), doesn't keep pushing and buzzing.
     *
     * @param chassisSpeeds the wanted speeds (m/s forward, m/s left, rad/s counter-clockwise)
     */
    public void drive(ChassisSpeeds chassisSpeeds) {
        ChassisSpeeds discreteSpeeds = ChassisSpeeds.discretize(chassisSpeeds, 0.02);

        targetStates = driveTrainKinematics.toSwerveModuleStates(discreteSpeeds);
        SwerveDriveKinematics.desaturateWheelSpeeds(targetStates, MAX_WHEEL_SPEED);

        if (chassisSpeeds.vxMetersPerSecond == 0 && chassisSpeeds.vyMetersPerSecond == 0
                && chassisSpeeds.omegaRadiansPerSecond == 0) {
            int backLeft = SwerveModule.ModuleName.Back_Left.ordinal();
            targetStates[backLeft] = new SwerveModuleState(0, modules[backLeft].getCurrentState().angle);
        }

        setStates(targetStates);

        inputs.XspeedInput = chassisSpeeds.vxMetersPerSecond;
        inputs.YspeedInput = chassisSpeeds.vyMetersPerSecond;
        inputs.rotationSpeedInput = chassisSpeeds.omegaRadiansPerSecond;
    }

    /**
     * Drives robot-relative with per-module acceleration feedforwards. Called by PathPlanner.
     *
     * @param chassisSpeeds the wanted speeds (m/s forward, m/s left, rad/s counter-clockwise)
     * @param feedforwards  PathPlanner's feedforwards (only the wheel accelerations are used)
     */
    public void drivePP(ChassisSpeeds chassisSpeeds, DriveFeedforwards feedforwards) {
        ChassisSpeeds discreteSpeeds = ChassisSpeeds.discretize(chassisSpeeds, 0.02);

        targetStates = driveTrainKinematics.toSwerveModuleStates(discreteSpeeds);
        SwerveDriveKinematics.desaturateWheelSpeeds(targetStates, MAX_WHEEL_SPEED);

        for (int i = 0; i < 4; i++) {
            targetStates[i] = modules[i].run(targetStates[i], feedforwards.accelerationsMPSSq()[i]);
        }

        inputs.XspeedInput = chassisSpeeds.vxMetersPerSecond;
        inputs.YspeedInput = chassisSpeeds.vyMetersPerSecond;
        inputs.rotationSpeedInput = chassisSpeeds.omegaRadiansPerSecond;
    }

    /**
     * Reads the modules (before using their states), updates the gyro and the pose estimate, checks odometry trust
     * and logs everything.
     */
    @Override
    public void periodic() {
        for (int i = 0; i < 4; i++) {
            positions[i] = modules[i].modulePeriodic();
            inputs.currentStates[i] = modules[i].getCurrentState();

            moduleDeltas[i] = new SwerveModulePosition(
                    positions[i].distanceMeters - previousPositions[i].distanceMeters,
                    positions[i].angle
            );

            previousPositions[i] = positions[i].copy();
        }

        gyro.update();
        poseEstimator.update(gyro.getRotation2d(), positions);
        currentPose = poseEstimator.getEstimatedPosition();
        Robot.setRobotPoseOnField(currentPose);

        updateOdometryTrust();

        Logger.recordOutput("DriveBase/estimatedPose", currentPose);
        Logger.recordOutput("DriveBase/ChassisSpeeds", getChassisSpeeds());
        Logger.recordOutput("DriveBase/targetStates", targetStates);

        inputs.activeCommand = this.getCurrentCommand() != null ? this.getCurrentCommand().getName() : "None";
        Logger.processInputs(getName(), inputs);
    }
}
