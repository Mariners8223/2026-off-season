package frc.robot.util;

import com.pathplanner.lib.util.FlippingUtil;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.Constants;
import frc.robot.Robot;
import frc.robot.RobotContainer;
import frc.robot.subsystems.Vision.VisionConstants;

/** Where things are on the field relative to the robot: the hub, the trenches and the alliance zone. */
public final class FieldGeometry {
    private FieldGeometry() {}

    // #region Hub

    /**
     * Gets our alliance's hub.
     *
     * @return the hub pose, flipped for the red alliance
     */
    public static Pose2d hubPose() {
        Pose2d hub = Constants.FieldConstants.HUB_POSITION;

        if (Robot.isRedAlliance) {
            hub = FlippingUtil.flipFieldPose(hub);
        }
        return hub;
    }

    /**
     * Gets the distance from the robot to the hub. With vision off the pose isn't trustworthy, so every shot is set
     * up like the manual one instead.
     *
     * @return the distance (meters), or {@link Constants.ShootingDistances#MANUAL_SHOOTING_DISTANCE} with vision off
     */
    public static double distanceFromHub() {
        if (!VisionConstants.VISION_ENABLED) {
            return Constants.ShootingDistances.MANUAL_SHOOTING_DISTANCE;
        }
        return RobotContainer.driveBase.getPose().getTranslation().getDistance(hubPose().getTranslation());
    }

    /**
     * Gets the field angle from the robot to the hub.
     *
     * @return the angle (radians)
     */
    public static double angleToHub() {
        return RobotContainer.driveBase.getAngleToPose(hubPose());
    }

    /**
     * Gets the field angle to the hub from where the robot will be in a moment (see DriveBase.getAngleToPoseFuture).
     *
     * @return the angle (radians)
     */
    private static double angleToHubFuture() {
        return RobotContainer.driveBase.getAngleToPoseFuture(hubPose());
    }

    /**
     * Gets the field angle that points the robot's back, where the shooter is, at the hub.
     *
     * @return the angle (radians, -pi to pi)
     */
    public static double shooterAngleToHub() {
        return MathUtil.angleModulus(angleToHubFuture() + Math.PI);
    }

    // #endregion

    // #region Shooting

    /**
     * Gets the angle the robot should face to shoot. The shooter is on the robot's back, so this points the back at
     * the hub inside the alliance zone, otherwise halfway between the hub and the nearest trench.
     *
     * @return the field angle (radians, -pi to pi)
     */
    public static double getShootingAngle() {
        double hubAngle = angleToHub();
        // Halfway is taken along the short way around: a plain (a + b) / 2 points the opposite way when the two
        // angles are on either side of +-pi (blue alliance, robot below the hub in the neutral zone).
        double targetAngle = inAllianceZone()
                ? hubAngle
                : hubAngle + MathUtil.angleModulus(getAngleToNearestTrench() - hubAngle) / 2;
        return MathUtil.angleModulus(targetAngle + Math.PI);
    }

    /**
     * Checks whether the robot is in its alliance zone.
     *
     * @return true if the robot's x is past the alliance-zone line
     */
    public static boolean inAllianceZone() {
        if (Robot.isRedAlliance) {
            return RobotContainer.driveBase.getPose().getX() > Constants.FieldConstants.RED_ALLIANCE_ZONE_X;
        } else {
            return RobotContainer.driveBase.getPose().getX() < Constants.FieldConstants.BLUE_ALLIANCE_ZONE_X;
        }
    }

    /**
     * Gets the field angle that points the robot's back, where the shooter is, at our alliance zone, straight toward
     * our driver station wall (used to pass balls home from the neutral zone).
     *
     * @return the field angle (radians): 0 on the blue alliance, pi on red
     */
    public static double shooterAngleToAllianceZone() {
        return Robot.isRedAlliance ? Math.PI : 0;
    }

    // #endregion

    // #region Trenches

    /**
     * Checks whether the robot is past our trenches, on the far side from our hub (out in the neutral zone or
     * further). Uses the trench end farthest from our wall, so the robot must be fully past both trenches.
     *
     * @return true if the robot's x is beyond our trenches
     */
    public static boolean beyondTrench() {
        double trenchX = Math.max(Constants.TrenchLocations.UP_TRENCH.getX(),
                Constants.TrenchLocations.DOWN_TRENCH.getX());
        double robotX = RobotContainer.driveBase.getPose().getX();

        if (Robot.isRedAlliance) {
            double redTrenchX = FlippingUtil.flipFieldPose(new Pose2d(trenchX, 0, new Rotation2d())).getX();
            return robotX < redTrenchX;
        }
        return robotX > trenchX;
    }

    /**
     * Gets the closer of our two trenches: the ones on the neutral-zone side of our hub.
     *
     * @return the nearest trench pose, flipped for the red alliance
     */
    public static Pose2d nearestTrench() {
        Pose2d upTrench = Constants.TrenchLocations.UP_TRENCH;
        Pose2d downTrench = Constants.TrenchLocations.DOWN_TRENCH;

        if (Robot.isRedAlliance) {
            upTrench = FlippingUtil.flipFieldPose(upTrench);
            downTrench = FlippingUtil.flipFieldPose(downTrench);
        }
        Translation2d robot = RobotContainer.driveBase.getPose().getTranslation();
        double distanceToUp = robot.getDistance(upTrench.getTranslation());
        double distanceToDown = robot.getDistance(downTrench.getTranslation());
        if (distanceToUp < distanceToDown) {
            return upTrench;
        } else {
            return downTrench;
        }
    }

    /**
     * Gets the field angle from the robot to the nearest trench.
     *
     * @return the angle (radians)
     */
    public static double getAngleToNearestTrench() {
        return RobotContainer.driveBase.getAngleToPose(nearestTrench());
    }

    // #endregion
}
