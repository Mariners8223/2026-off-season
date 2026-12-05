package frc.robot.subsystems.DriveTrain.SwerveModules;

import com.pathplanner.lib.config.ModuleConfig;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import frc.util.PIDFGains;

/**
 * Per-module swerve constants (one enum value per module, in the same order as {@link SwerveModule.ModuleName}),
 * plus the constants shared by all modules.
 */
public enum DevBotConstants {
    FRONT_LEFT(4, 5, 6,
            false, false, -0.359619,
            new PIDFGains(50, 0, 0),
            new PIDFGains(25, 20, 0, 0, 0.001, 0.05),
            0.12069, 2.4564, 0.50368, 0.40371, 1.7422, 0.25834),

    FRONT_RIGHT(1, 2, 3,
            false, false, 0.081299,
            new PIDFGains(50, 0, 0),
            new PIDFGains(25, 20, 0, 0, 0.001, 0.05),
            0.045019, 2.4174, 0.76547, 0.3149, 1.7429, 0.10638),

    BACK_LEFT(7, 8, 9,
            false, false, 0.003174,
            new PIDFGains(50, 0, 0),
            new PIDFGains(25, 20, 0, 0, 0.001, 0.05),
            0.061361, 2.5147, 0.54424, 0.35616, 1.6894, 0.1793),

    BACK_RIGHT(10, 11, 12,
            false, false, -0.08252,
            new PIDFGains(50, 0, 0),
            new PIDFGains(25, 20, 0, 0, 0.001, 0.05),
            0.16489, 2.4765, 0.35734, 0.37585, 1.7989, 0.12709);

    public static final double DRIVE_GEAR_RATIO = 6.75;
    public static final double STEER_GEAR_RATIO = 12.8;
    public static final double WHEEL_RADIUS_METERS = 0.0508;
    public static final double WHEEL_CIRCUMFERENCE_METERS = 2 * Math.PI * WHEEL_RADIUS_METERS;
    public static final double MAX_WHEEL_LINEAR_VELOCITY = 4.7;
    /** TalonFX stator current limit (amps). */
    public static final int DRIVE_MOTOR_CURRENT_LIMIT = 60;
    /** TalonFX supply current limit (amps). */
    public static final int DRIVE_MOTOR_CURRENT_THRESHOLD = 40;

    /** Acceleration and jerk limits for the drive motor (set on the motor, but driving uses plain Velocity). */
    public static final TrapezoidProfile.Constraints DRIVE_CONSTRAINTS = new TrapezoidProfile.Constraints(18, 100);

    /** Velocity and acceleration limits for the steer motor (set on the motor, but steering uses plain Position). */
    public static final TrapezoidProfile.Constraints STEER_CONSTRAINTS = new TrapezoidProfile.Constraints(20, 25);

    /**
     * The module as PathPlanner sees it: one Kraken X60 drive motor per module. (A Kraken X60's free speed through
     * DRIVE_GEAR_RATIO on this wheel is the 4.7 m/s above; a Falcon 500 would give 5.0 m/s.)
     */
    public static final ModuleConfig MODULE_CONFIG = new ModuleConfig(
            WHEEL_RADIUS_METERS,
            MAX_WHEEL_LINEAR_VELOCITY,
            0.9,
            DCMotor.getKrakenX60(1),
            DRIVE_GEAR_RATIO,
            DRIVE_MOTOR_CURRENT_LIMIT,
            1);

    public final int driveMotorId;
    public final int steerMotorId;
    /** CAN id of the module's CANcoder. */
    public final int absoluteEncoderId;

    /** true = counter-clockwise positive. */
    public final boolean isDriveInverted;

    /** true = counter-clockwise positive. */
    public final boolean isSteerInverted;

    /** The CANcoder reading (rotations) when the module points forward. */
    public final double absoluteZeroOffset;

    /** Drive velocity PID (volts per meter per second). */
    public final PIDFGains driveMotorPid;

    /** Steer position PID (volts per rotation). */
    public final PIDFGains steerMotorPid;

    /** Drive static friction (volts). Used as the drive motor deadband on the real robot. */
    public final double driveKs;

    /** Drive velocity feedforward (volts per meter per second). */
    public final double driveKv;

    /** Drive acceleration feedforward (volts per meter per second squared). */
    public final double driveKa;

    /** Steer static friction (volts). Used as the steer motor deadband on the real robot. */
    public final double steerKs;

    /** Steer velocity gain (volts per rotation per second). Only used by the simulation. */
    public final double steerKv;

    /** Steer acceleration gain (volts per rotation per second squared). Only used by the simulation. */
    public final double steerKa;

    DevBotConstants(int driveMotorId, int steerMotorId, int absoluteEncoderId, boolean isDriveInverted,
                    boolean isSteerInverted, double absoluteZeroOffset, PIDFGains driveMotorPid, PIDFGains steerMotorPid,
                    double driveKs, double driveKv, double driveKa, double steerKs, double steerKv, double steerKa) {
        this.driveMotorId = driveMotorId;
        this.steerMotorId = steerMotorId;
        this.absoluteEncoderId = absoluteEncoderId;

        this.isDriveInverted = isDriveInverted;
        this.isSteerInverted = isSteerInverted;
        this.absoluteZeroOffset = absoluteZeroOffset;
        this.driveMotorPid = driveMotorPid;
        this.steerMotorPid = steerMotorPid;

        this.driveKs = driveKs;
        this.driveKv = driveKv;
        this.driveKa = driveKa;

        this.steerKs = steerKs;
        this.steerKv = steerKv;
        this.steerKa = steerKa;
    }
}
