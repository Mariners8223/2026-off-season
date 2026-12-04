package frc.robot.commands.Drive;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import frc.robot.Robot;
import frc.robot.RobotContainer;
import frc.robot.subsystems.DriveTrain.DriveBase;

import frc.robot.subsystems.DriveTrain.SwerveModules.DevBotConstants;

import static frc.robot.subsystems.DriveTrain.DriveBaseConstants.DISTANCE_BETWEEN_WHEELS_HORIZONTAL;
import static frc.robot.subsystems.DriveTrain.DriveBaseConstants.DISTANCE_BETWEEN_WHEELS_VERTICAL;

public class DriveCommand extends Command {

    private final DriveBase driveBase;
    private final CommandPS5Controller controller;
    private static double MAX_FREE_WHEEL_SPEED;
    private static double MAX_OMEGA_RAD_PER_SEC;
    public static double driveBaseRadius = Math.hypot(DISTANCE_BETWEEN_WHEELS_HORIZONTAL / 2, DISTANCE_BETWEEN_WHEELS_VERTICAL / 2);

    public DriveCommand(DriveBase driveBase, CommandPS5Controller controller) {
        this.driveBase = driveBase;
        this.controller = controller;
        addRequirements(this.driveBase);
        setName("DriveCommand");

        MAX_FREE_WHEEL_SPEED = DevBotConstants.MAX_WHEEL_LINEAR_VELOCITY;
        MAX_OMEGA_RAD_PER_SEC = MAX_FREE_WHEEL_SPEED / driveBaseRadius;
    }

    @Override
    public void initialize() {
        driveBase.drive(new ChassisSpeeds());
    }

    public static double deadBand(double value) {
        return Math.abs(value) > 0.1 ? value : 0;
    }

    public static void slowSpeed(){
        MAX_FREE_WHEEL_SPEED = DevBotConstants.MAX_WHEEL_LINEAR_VELOCITY * 0.63;//3ms

        MAX_OMEGA_RAD_PER_SEC = MAX_FREE_WHEEL_SPEED / driveBaseRadius;
    }

    public static void fullSpeed(){
        MAX_FREE_WHEEL_SPEED = DevBotConstants.MAX_WHEEL_LINEAR_VELOCITY;

        MAX_OMEGA_RAD_PER_SEC = MAX_FREE_WHEEL_SPEED / driveBaseRadius;
    }


    @Override
    public void execute() {
        //calculates a value from 1 to the max wheel speed based on the R2 axis
        // double R2Axis = (1 - (0.5 + controller.getR2Axis() / 2)) * (driveBase.MAX_FREE_WHEEL_SPEED - 1) + 1;
        // double R2Axis  = 1 - (0.5 + controller.getRightTriggerAxis() / 2);
        double R2Axis  = 1 - controller.getR2Axis();

        if(R2Axis <= 0.5) {
            R2Axis = 0.5;
        }

        //sets the value of the 3 vectors we need (accounting for drift)
        double leftX = -deadBand(controller.getLeftY());
        double leftY = -deadBand(controller.getLeftX());
        double rightX = -deadBand(controller.getRightX());

        // While feeding a shot, hold the wheels in an X so the robot can't be pushed.
        // Moving either stick still drives normally.
        if (RobotContainer.xLockWhileShooting && leftX == 0 && leftY == 0 && rightX == 0) {
            driveBase.setStatesX();
            return;
        }

        leftX *= R2Axis * MAX_FREE_WHEEL_SPEED;
        leftY *= R2Axis * MAX_FREE_WHEEL_SPEED;
        rightX *= R2Axis * MAX_OMEGA_RAD_PER_SEC;

        ChassisSpeeds fieldRelativeSpeeds = new ChassisSpeeds(leftX, leftY, rightX);

        //fix: CHANGE: getRotation2d() (raw gyro) -> getHeading() (pose-estimator field heading).
        // REASON: the raw gyro is no longer reset to the field, and the estimator heading is the one vision can
        // correct. Field-relative driving now heals after a bad heading instead of staying skewed all match.
        //fix: PREVIOUS VERSION (before the fix):
        //    Rotation2d gyroAngle = driveBase.getRotation2d();
        Rotation2d gyroAngle = driveBase.getHeading();

        if(Robot.isRedAlliance) gyroAngle = gyroAngle.plus(Rotation2d.fromDegrees(180));

        ChassisSpeeds robotRelativeSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(fieldRelativeSpeeds, gyroAngle);

        //drives the robot with the values
        driveBase.drive(robotRelativeSpeeds);
    }
}
