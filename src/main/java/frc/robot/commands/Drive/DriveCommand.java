package frc.robot.commands.Drive;

import static frc.robot.subsystems.DriveTrain.DriveBaseConstants.TRACK_WIDTH_METERS;
import static frc.robot.subsystems.DriveTrain.DriveBaseConstants.WHEELBASE_METERS;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import frc.robot.Robot;
import frc.robot.RobotContainer;
import frc.robot.subsystems.DriveTrain.DriveBase;
import frc.robot.subsystems.DriveTrain.SwerveModules.DevBotConstants;

/**
 * The default teleop drive: field-relative, left stick moves, right stick X turns. Holding R2 slows down (down to
 * half speed), and the top speed is lower while intaking ({@link #slowSpeed}). While
 * {@link RobotContainer#xLockWhileShooting} is true and no stick is moved, the wheels lock in an X.
 */
public class DriveCommand extends Command {
    /** Distance from the robot center to a wheel (meters). */
    private static final double DRIVE_BASE_RADIUS_METERS = Math.hypot(WHEELBASE_METERS / 2, TRACK_WIDTH_METERS / 2);

    /** Top speed while intaking, as a fraction of full speed (about 3 m/s). */
    private static final double SLOW_SPEED_FRACTION = 0.63;

    /** The current top wheel speed (m/s): full speed, or slower while intaking. */
    private static double maxWheelSpeed;

    /** The turn rate that spins the wheels at {@link #maxWheelSpeed}. */
    private static double maxOmegaRadPerSec;

    // Full speed until something slows it down (AimDriving reads the top speed before any DriveCommand may exist).
    static {
        fullSpeed();
    }

    private final DriveBase driveBase;
    private final CommandPS5Controller controller;

    /**
     * Creates the command and sets the top speed to full speed.
     *
     * @param driveBase  the drivetrain
     * @param controller the driver controller
     */
    public DriveCommand(DriveBase driveBase, CommandPS5Controller controller) {
        this.driveBase = driveBase;
        this.controller = controller;
        addRequirements(this.driveBase);
        setName("DriveCommand");

        fullSpeed();
    }

    /** Stops the robot. */
    @Override
    public void initialize() {
        driveBase.drive(new ChassisSpeeds());
    }

    /**
     * Ignores small stick values (stick drift).
     *
     * @param value the stick value
     * @return 0 if |value| is 0.1 or less, otherwise the value
     */
    private static double deadBand(double value) {
        return Math.abs(value) > 0.1 ? value : 0;
    }

    /** Lowers the top speed to {@link #SLOW_SPEED_FRACTION} of full speed (used while intaking). */
    public static void slowSpeed() {
        maxWheelSpeed = DevBotConstants.MAX_WHEEL_LINEAR_VELOCITY * SLOW_SPEED_FRACTION;
        maxOmegaRadPerSec = maxWheelSpeed / DRIVE_BASE_RADIUS_METERS;
    }

    /** Sets the top speed back to full speed. */
    public static void fullSpeed() {
        maxWheelSpeed = DevBotConstants.MAX_WHEEL_LINEAR_VELOCITY;
        maxOmegaRadPerSec = maxWheelSpeed / DRIVE_BASE_RADIUS_METERS;
    }

    /**
     * Gets the current top driving speed, so AimDriving slows down while intaking too.
     *
     * @return the top wheel speed (meters per second): full speed, or {@link #SLOW_SPEED_FRACTION} of it while
     *         intaking
     */
    public static double getMaxWheelSpeed() {
        return maxWheelSpeed;
    }

    /** Drives from the sticks (field-relative, flipped for red). While feeding a shot with the sticks still, holds the wheels in an X instead. */
    @Override
    public void execute() {
        // 1 with R2 released, down to 0.5 with R2 fully pressed.
        double speedMultiplier = 1 - controller.getR2Axis();

        if (speedMultiplier <= 0.5) {
            speedMultiplier = 0.2;
        }

        double xSpeed = -deadBand(controller.getLeftY());
        double ySpeed = -deadBand(controller.getLeftX());
        double rotationSpeed = -deadBand(controller.getRightX());

        // While feeding a shot, hold the wheels in an X so the robot can't be pushed.
        // Moving either stick still drives normally.
        if (RobotContainer.xLockWhileShooting && xSpeed == 0 && ySpeed == 0 && rotationSpeed == 0) {
            driveBase.setStatesX();
            return;
        }

        xSpeed *= speedMultiplier * maxWheelSpeed;
        ySpeed *= speedMultiplier * maxWheelSpeed;
        rotationSpeed *= speedMultiplier * maxOmegaRadPerSec;

        ChassisSpeeds fieldRelativeSpeeds = new ChassisSpeeds(xSpeed, ySpeed, rotationSpeed);

        // The pose-estimator heading (not the raw gyro), so vision can correct it.
        Rotation2d fieldHeading = driveBase.getHeading();

        if (Robot.isRedAlliance) fieldHeading = fieldHeading.plus(Rotation2d.fromDegrees(180));

        ChassisSpeeds robotRelativeSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(fieldRelativeSpeeds, fieldHeading);

        driveBase.drive(robotRelativeSpeeds);
    }
}
