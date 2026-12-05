package frc.robot.subsystems.Vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;

/** Vision settings: the master switch, the field layout, frame filters, trust (std devs) and the cameras. */
public final class VisionConstants {

    /**
     * Master switch for vision. false = no cameras are created and no vision measurements are used.
     * The pose then comes only from wheel odometry + the gyro (and the auto start pose from PathPlanner),
     * Vision.isPoseConfident() returns true so shooting isn't blocked, and the dashboard shows "Vision Enabled" = false.
     */
    public static final boolean VISION_ENABLED = true;

    /**
     * 2026 has two field layouts (Welded and AndyMark). This value, the layout uploaded to the PhotonVision
     * coprocessor (Settings > Import Settings > AprilTag Layout) and the event's field must all match: coprocessor
     * multi-tag uses the coprocessor's copy, so a mismatch shifts every multi-tag pose.
     */
    public static final AprilTagFieldLayout FIELD_LAYOUT =
            AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);

    /** Max |z| of a multi-tag robot pose (the robot is on the floor, so a large z means a bad solve). */
    public static final double MAX_HEIGHT_DEVIATION_METERS = 0.1;

    /**
     * Max RMS reprojection error of a multi-tag solve. (Multi-tag ambiguity is always 0, so this is the real quality
     * check.) Lenient on purpose: check "Reprojection Error" in the logs and tighten it later.
     */
    public static final double MAX_MULTI_REPROJECTION_ERROR_PIXELS = 4.0;

    /**
     * Max ambiguity of a single-tag frame. Single-tag poses are solved with the gyro heading, so the ambiguous "flip"
     * matters little; this only throws out really bad detections such as a half-covered tag.
     */
    public static final double MAX_SINGLE_AMBIGUITY = 0.3;

    /**
     * Max average distance to the tags. Multi-tag is the more reliable solve at range, so its limit is higher. Std
     * devs grow with distance squared, so far frames are trusted less instead of being rejected.
     */
    public static final double MAX_DISTANCE_FROM_TARGET_SINGLE_METERS = 3.0;
    public static final double MAX_DISTANCE_FROM_TARGET_MULTI_METERS = 5.0;

    /** Vision is ignored while spinning faster than this (motion blur and timestamp error). */
    public static final double MAX_YAW_RATE_DEG_PER_SEC = 360;

    /**
     * Vision is ignored while the robot is tilted more than this (pitch or roll), e.g. on the bump: robotToCamera
     * assumes the robot is flat.
     */
    public static final double MAX_TILT_DEG = 5;

    /**
     * A heading jump bigger than this between two loops is treated as a pose reset, and the heading buffer is
     * cleared (frames from before the reset must not be solved with a heading between the old and new one).
     */
    public static final double HEADING_RESET_JUMP_DEG = 30;

    /** Multiplier for multi-tag std devs (x/y and heading). */
    public static final double MULTI_TAG_STD_DEV_FACTOR = 0.5;

    /**
     * Right after a collision or wheel slip the wheels are wrong, so the x/y std dev is multiplied by this
     * (0.3 = trust vision about 3x more). The heading is not changed, because the gyro still measures turning
     * correctly during a hit.
     */
    public static final double ODOMETRY_UNTRUSTED_STD_DEV_FACTOR = 0.3;

    /** How long vision is trusted more after the last collision / slip. */
    public static final double ODOMETRY_UNTRUSTED_TIME_SECONDS = 1.0;

    /**
     * The pose counts as "confident" only if a good multi-tag frame (2+ tags) was accepted in the last this-many
     * seconds, and there was no collision / wheel slip after it. Shooting aims by the pose, so the robot doesn't feed
     * automatically without a confident pose (the manual shot still works).
     * TUNE: if "Vision/Pose Confident" goes false too often while shooting from normal spots, raise it.
     */
    public static final double POSE_CONFIDENT_TIME_SECONDS = 5.0;

    private VisionConstants() {}

    /**
     * The cameras: PhotonVision name, position on the robot and trust factors.
     * <p>
     * Positions are in meters from the robot center on the floor (+x forward, +y left, +z up). Rotation3d takes roll,
     * pitch, yaw in radians: negative pitch tilts the camera up, yaw 0 faces forward and is counter-clockwise
     * positive. To check the cameras, put the robot where both see tags and compare
     * "Vision/Front Camera/Accepted Poses" with "Vision/Back Camera/Accepted Poses" in AdvantageScope: they should
     * land on the same spot.
     */
    public enum CameraConstants {
        // Right side, 15 degrees right of forward.
        // FRONT_CAMERA("Front Camera",
        //         new Transform3d(
        //                 -0.095, -0.295, 0.525,
        //                 new Rotation3d(Math.toRadians(17), Math.toRadians(-6), Math.toRadians(-15))),
        //         0.2, 0.3),

        // Right side, facing backwards (165 degrees right of forward).
        BACK_CAMERA("Back Camera",
                new Transform3d(
                        -0.135, -0.295, 0.525,
                        new Rotation3d(Math.toRadians(-17), 0, Math.toRadians(-165))),
                0.2, 0.3);

        /** The camera name in PhotonVision (also used in log keys). */
        public final String cameraName;

        /** Base x/y standard deviation (grows with distance squared, see Vision.getStdDevs). */
        public final double xyStdFactor;

        /** Base heading standard deviation (multi-tag frames only). */
        public final double thetaStdFactor;

        /** Camera position and angle relative to the robot center on the floor. */
        public final Transform3d robotToCamera;

        CameraConstants(String name, Transform3d robotToCamera, double xyStdFactor, double thetaStdFactor) {
            this.cameraName = name;
            this.robotToCamera = robotToCamera;
            this.xyStdFactor = xyStdFactor;
            this.thetaStdFactor = thetaStdFactor;
        }

        /**
         * Gets the camera name.
         *
         * @return the PhotonVision camera name
         */
        @Override
        public String toString() {
            return cameraName;
        }
    }
}
