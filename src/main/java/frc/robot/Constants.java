// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;

/** Robot-wide constants. Subsystem constants live next to their subsystem (e.g. HoodConstants). */
public final class Constants {
    private Constants() {}

    /** Which robot the code runs as. Only REPLAY changes anything (see the Robot constructor). */
    public enum RobotType {
        COMPETITION,
        DEVELOPMENT,
        REPLAY
    }

    public static final RobotType ROBOT_TYPE = RobotType.DEVELOPMENT;

    /**
     * How far off the shooting angle the robot may be and still feed (degrees). If feeding starts too late because
     * the robot can't settle this close, look at "Shooter/Aim Error deg" and raise it.
     */
    public static final double SHOOTING_ANGLE_TOLERANCE_DEG = 2;

    /** Fixed shooting distances (meters, hub center to robot center). */
    public static final class ShootingDistances {
        private ShootingDistances() {}

        /** The "warm up shooter bump" auto command spins the flywheel up for this distance. */
        public static final double AUTO_BUMP_SHOOTING_DISTANCE = 3;

        /** The "warm up shooter trench" auto command spins the flywheel up for this distance. */
        public static final double AUTO_TRENCH_SHOOTING_DISTANCE = 7;

        /**
         * The distance used instead of the real one while vision is off (see FieldGeometry.distanceFromHub).
         * TODO: measure on the real robot: put the bumper against the hub and check "Distance to Hub" on Elastic
         * (when the pose is good). 1.8 is a starting guess.
         */
        public static final double MANUAL_SHOOTING_DISTANCE = 1.8;
    }

    /** Blue-alliance field positions (flip them for red). */
    public static final class FieldConstants {
        private FieldConstants() {}

        public static final Pose2d HUB_POSITION = new Pose2d(4.611, 4.046, new Rotation2d());

        /** The robot is in its alliance zone when x is above this (red alliance). */
        public static final double RED_ALLIANCE_ZONE_X = 12;

        /** The robot is in its alliance zone when x is below this (blue alliance). */
        public static final double BLUE_ALLIANCE_ZONE_X = 4;
    }

    /** The four trench positions. "Up" is the high-y side of the field. */
    public static final class TrenchLocations {
        private TrenchLocations() {}

        public static final Pose2d UP_RIGHT_TRENCH = new Pose2d(5.825, 7.341, new Rotation2d());
        public static final Pose2d UP_LEFT_TRENCH = new Pose2d(3.573, 7.341, new Rotation2d());
        public static final Pose2d DOWN_RIGHT_TRENCH = new Pose2d(5.760, 0.652, new Rotation2d());
        public static final Pose2d DOWN_LEFT_TRENCH = new Pose2d(3.560, 0.652, new Rotation2d());
    }
}
