package frc.robot.util;

import com.pathplanner.lib.util.FlippingUtil;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.Constants;
import frc.robot.Robot;
import frc.robot.RobotContainer;

/**
 * Where things are on the field relative to the robot: the hub, the trenches and the alliance zone.
 * All positions are flipped for the red alliance.
 */
public final class FieldGeometry {
    private FieldGeometry() {}

    // #region Hub
    public static Pose2d hubPose() {
        Pose2d hub = Constants.FieldConstants.HUB_POSITION;

        if (Robot.isRedAlliance) {
            hub = FlippingUtil.flipFieldPose(hub);
        }
        return hub;
    }

    public static double distanceFromHub() {
        return 1;
        //TODO: UNDO: return RobotContainer.driveBase.getPose().getTranslation().getDistance(hubPose().getTranslation());
    }

    public static double angleToHub() {
        return RobotContainer.driveBase.getAngleToPose(hubPose());
    }
    // #endregion

    // #region Shooting and passing
    public static double passDistance() {
        return (distanceFromHub() + getDistanceToNearestTrench()) / 2;
    }

    public static double getShootingAngle() {
        if (inAllianceZone()) {
            return angleToHub();
        } else {
            return (getAngleToNearestTrench() + angleToHub()) / 2;
        }
    }

    public static boolean inAllianceZone() {
        if (Robot.isRedAlliance)
            return RobotContainer.driveBase.getPose().getX() > Constants.FieldConstants.RED_ALLIANCE_ZONE_X;
        else
            return RobotContainer.driveBase.getPose().getX() < Constants.FieldConstants.BLUE_ALLIANCE_ZONE_X;
    }
    // #endregion

    // #region Trenches
    public static Pose2d nearestTrench() {
        Pose2d upTrench;
        Pose2d downTrench;

        if (Robot.isRedAlliance) {
            upTrench = Constants.TrenchLocations.upLeftTrench;
            downTrench = Constants.TrenchLocations.downLeftTrench;
        } else {
            upTrench = Constants.TrenchLocations.upRightTrench;
            downTrench = Constants.TrenchLocations.downRightTrench;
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

    public static double getDistanceToNearestTrench() {
        return RobotContainer.driveBase.getPose().getTranslation().getDistance(nearestTrench().getTranslation());
    }

    public static double getAngleToNearestTrench() {
        return RobotContainer.driveBase.getAngleToPose(nearestTrench());
    }
    // #endregion
}
