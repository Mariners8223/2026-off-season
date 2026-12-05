package frc.robot.subsystems.DriveTrain;

import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;

import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.subsystems.DriveTrain.SwerveModules.DevBotConstants;
import frc.util.PIDFGains;

/** Drivetrain geometry, gyro, PathPlanner settings and odometry-trust thresholds. */
public final class DriveBaseConstants {
    /** Distance between the front and back wheels (meters, along the robot's x axis). */
    public static final double WHEELBASE_METERS = 0.54819;

    /** Distance between the left and right wheels (meters, along the robot's y axis). */
    public static final double TRACK_WIDTH_METERS = 0.5044;

    /** Module positions from the robot center, in order: front left, front right, back left, back right. */
    public static final Translation2d[] MODULE_TRANSLATIONS = new Translation2d[]{
            new Translation2d(WHEELBASE_METERS / 2, TRACK_WIDTH_METERS / 2),
            new Translation2d(WHEELBASE_METERS / 2, -TRACK_WIDTH_METERS / 2),
            new Translation2d(-WHEELBASE_METERS / 2, TRACK_WIDTH_METERS / 2),
            new Translation2d(-WHEELBASE_METERS / 2, -TRACK_WIDTH_METERS / 2)};

    public static final int PIGEON_ID = 13;

    /**
     * The Pigeon is mounted upside down (it read roll = 180 on a flat floor). Without this, Vision's tilt check
     * ("Vision/Tilt deg") reads 180 and rejects every frame as "Robot Tilted".
     */
    public static final double PIGEON_MOUNT_ROLL_DEG = 180;

    private DriveBaseConstants() {}

    /** PathPlanner settings. */
    public static final class PathPlanner {
        public static final ModuleConfig MODULE_CONFIG = DevBotConstants.MODULE_CONFIG;

        /** Used only if the PathPlanner GUI settings can't be loaded (mass 63 kg, moment of inertia 6 kg m^2). */
        public static final RobotConfig ROBOT_CONFIG = new RobotConfig(
                63,
                6,
                MODULE_CONFIG,
                MODULE_TRANSLATIONS);

        /** PID for the robot heading while following a path (radians → radians per second). */
        public static final PIDFGains THETA_PID = new PIDFGains(7, 2, 0.05);

        /** PID for the robot position while following a path (meters → meters per second). */
        public static final PIDFGains XY_PID = new PIDFGains(5, 0.2, 0.1);

        private PathPlanner() {}
    }

    /**
     * Thresholds for detecting moments when the wheel odometry can't be trusted (a hit or a wheel slip). When one is
     * detected, Vision trusts the camera more for a short time (see VisionConstants).
     */
    public static final class OdometryTrust {
        /**
         * A horizontal acceleration above this (in g) counts as a collision.
         * TUNE: look at "DriveBase/Odometry Trust/Acceleration G" while driving hard WITHOUT hitting anything.
         * This must be above the highest value you see there, otherwise normal driving counts as a collision.
         */
        public static final double COLLISION_THRESHOLD_G = 2.0;

        /**
         * A wheel whose speed (after removing the part that comes from the robot turning) is further than this (m/s)
         * from the average of all 4 wheels counts as slipping.
         * TUNE: look at "DriveBase/Odometry Trust/Skid Deviation mps" while driving and turning normally.
         * This must be above what you see there.
         */
        public static final double SKID_THRESHOLD_MPS = 0.5;

        private OdometryTrust() {}
    }
}
