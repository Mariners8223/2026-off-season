package frc.robot.commands.Drive;

import java.util.function.Supplier;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import frc.robot.Robot;
import frc.robot.RobotContainer;
import frc.robot.subsystems.DriveTrain.DriveBase;
import frc.robot.subsystems.DriveTrain.DriveBaseConstants;
import frc.robot.subsystems.DriveTrain.SwerveModules.DevBotConstants;

/**
 * Field-relative driving with the left stick while a PID turns the robot to a target heading. Holding R2 slows down
 * (down to 10% speed). While {@link RobotContainer#xLockWhileShooting} is true and the left stick is centered, the
 * wheels lock in an X. Stops the robot when it ends.
 */
public class AimDriving extends Command {
    private static final double MAX_WHEEL_SPEED = DevBotConstants.MAX_WHEEL_LINEAR_VELOCITY;

    private final DriveBase driveBase;
    private final CommandPS5Controller controller;

    /** The heading to face (field, radians), read every loop. */
    private final Supplier<Double> angleSupplier;
    private final PIDController thetaController = DriveBaseConstants.PathPlanner.THETA_PID.createPIDController();

    /**
     * Creates the command.
     *
     * @param driveBase     the drivetrain
     * @param controller    the driver controller
     * @param angleSupplier the heading to face (field, radians)
     */
    public AimDriving(DriveBase driveBase, CommandPS5Controller controller, Supplier<Double> angleSupplier) {
        this.driveBase = driveBase;
        this.controller = controller;
        this.angleSupplier = angleSupplier;
        addRequirements(this.driveBase);
        setName("AimDriving");

        thetaController.enableContinuousInput(-Math.PI, Math.PI);
    }

    /** Stops the robot and resets the turn PID. */
    @Override
    public void initialize() {
        driveBase.drive(new ChassisSpeeds());
        thetaController.reset();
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

    /** Drives with the left stick (R2 slows it down to 10%) while the turn PID faces the supplied angle. While feeding a shot with the stick still, holds the wheels in an X instead. */
    @Override
    public void execute() {
        thetaController.setSetpoint(angleSupplier.get());

        // 1 with R2 released, down to 0.1 with R2 fully pressed.
        double speedMultiplier = 1 - controller.getR2Axis();

        if (speedMultiplier <= 0.1) speedMultiplier = 0.1;

        double xSpeed = -deadBand(controller.getLeftY());
        double ySpeed = -deadBand(controller.getLeftX());

        // While feeding a shot (already aimed), hold the wheels in an X so the robot can't be pushed.
        // Moving the left stick still drives normally.
        if (RobotContainer.xLockWhileShooting && xSpeed == 0 && ySpeed == 0) {
            driveBase.setStatesX();
            return;
        }

        xSpeed *= speedMultiplier * MAX_WHEEL_SPEED;
        ySpeed *= speedMultiplier * MAX_WHEEL_SPEED;

        ChassisSpeeds fieldRelativeSpeeds = new ChassisSpeeds(xSpeed, ySpeed,
                thetaController.calculate(driveBase.getPose().getRotation().getRadians()));

        Rotation2d fieldHeading = driveBase.getHeading();
        if (Robot.isRedAlliance) fieldHeading = fieldHeading.plus(Rotation2d.fromDegrees(180));

        ChassisSpeeds robotRelativeSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(fieldRelativeSpeeds, fieldHeading);

        driveBase.drive(robotRelativeSpeeds);
    }

    /**
     * Stops the robot.
     *
     * @param interrupted unused
     */
    @Override
    public void end(boolean interrupted) {
        driveBase.drive(new ChassisSpeeds());
    }
}
