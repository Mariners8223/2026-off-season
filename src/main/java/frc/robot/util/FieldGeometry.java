package frc.robot.util;

import com.pathplanner.lib.util.FlippingUtil;

import edu.wpi.first.math.geometry.Pose2d;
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

    // #endregion

    // #region Shooting

    /**
     * Gets the angle the robot should face to shoot: at the hub inside the alliance zone, otherwise halfway between
     * the hub and the nearest trench.
     *
     * @return the field angle (radians)
     */
    public static double getShootingAngle() {
        if (inAllianceZone()) {
            return angleToHub();
        } else {
            return (getAngleToNearestTrench() + angleToHub()) / 2;
        }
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

    // #endregion

    // #region Trenches

    /**
     * Gets the closer of our two trenches (the "left" ones on red, the "right" ones on blue; not flipped).
     *
     * @return the nearest trench pose
     */
    public static Pose2d nearestTrench() {
        Pose2d upTrench;
        Pose2d downTrench;

        if (Robot.isRedAlliance) {
            upTrench = Constants.TrenchLocations.UP_LEFT_TRENCH;
            downTrench = Constants.TrenchLocations.DOWN_LEFT_TRENCH;
        } else {
            upTrench = Constants.TrenchLocations.UP_RIGHT_TRENCH;
            downTrench = Constants.TrenchLocations.DOWN_RIGHT_TRENCH;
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
