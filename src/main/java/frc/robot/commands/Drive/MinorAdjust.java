package frc.robot.commands.Drive;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot;
import frc.robot.subsystems.DriveTrain.DriveBase;

/** Drives slowly (0.3 m/s per axis) in a fixed field direction, for small position fixes (D-pad). */
public class MinorAdjust extends Command {
    /** The field directions, from the driver's point of view, with their speeds (m/s). */
    public enum AdjustmentDirection {
        LEFT(0, 0.3),
        RIGHT(0, -0.3),
        FORWARD(0.3, 0),
        BACKWARDS(-0.3, 0),
        FRONT_RIGHT(0.3, -0.3),
        FRONT_LEFT(0.3, 0.3),
        BACK_RIGHT(-0.3, -0.3),
        BACK_LEFT(-0.3, 0.3);

        private final double vX;
        private final double vY;

        AdjustmentDirection(double vX, double vY) {
            this.vX = vX;
            this.vY = vY;
        }

        /**
         * Gets the forward speed.
         *
         * @return the x speed (m/s, away from the driver)
         */
        public double getVX() {
            return vX;
        }

        /**
         * Gets the sideways speed.
         *
         * @return the y speed (m/s, to the driver's left)
         */
        public double getVY() {
            return vY;
        }
    }

    private final DriveBase driveBase;
    private final AdjustmentDirection direction;

    /**
     * Creates the command (named "Minor Adjust &lt;direction&gt;").
     *
     * @param driveBase the drivetrain
     * @param direction which way to move
     */
    public MinorAdjust(DriveBase driveBase, AdjustmentDirection direction) {
        this.driveBase = driveBase;
        this.direction = direction;

        setName("Minor Adjust " + direction);
        addRequirements(driveBase);
    }

    /** Drives at the direction's speed, field-relative (flipped for red). */
    @Override
    public void execute() {
        Rotation2d fieldHeading = driveBase.getHeading();
        if (Robot.isRedAlliance) fieldHeading = fieldHeading.plus(Rotation2d.fromDegrees(180));

        ChassisSpeeds fieldRelative = new ChassisSpeeds(direction.getVX(), direction.getVY(), 0);
        ChassisSpeeds robotRelative = ChassisSpeeds.fromFieldRelativeSpeeds(fieldRelative, fieldHeading);

        driveBase.drive(robotRelative);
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
