package frc.robot.subsystems.Vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;

/** Vision settings: the master switch, the field layout, frame filters, trust (std devs) and the cameras. */
public final class VisionConstants {

    /**
     * Set to true only after the real mount is in {@link CameraConstants#LIMELIGHT}. With a wrong mount every vision
     * pose is wrong, so vision stays off until then.
     */
    public static final boolean LIMELIGHT_MOUNT_MEASURED = false;

    /**
     * Master switch for vision. false = no cameras are created and no vision measurements are used.
     * The pose then comes only from wheel odometry + the gyro (and the auto start pose from PathPlanner),
     * Vision.isPoseConfident() returns true so shooting isn't blocked, and the dashboard shows "Vision Enabled" = false.
     */
    public static final boolean VISION_ENABLED = LIMELIGHT_MOUNT_MEASURED;

    /**
     * 2026 has two field layouts (Welded and AndyMark). This value, the field map (.fmap) uploaded in the
     * Limelight web page and the event's field must all match: the Limelight solves with its own copy, so a mismatch
     * shifts every pose.
     */
    public static final AprilTagFieldLayout FIELD_LAYOUT =
            AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);

    /** Max |z| of a multi-tag robot pose (the robot is on the floor, so a large z means a bad solve). */
    public static final double MAX_HEIGHT_DEVIATION_METERS = 0.1;

    /**
     * Max RMS reprojection error of a multi-tag solve. (Multi-tag ambiguity is always 0, so this is the real quality
     * check.) PhotonVision only: the Limelight doesn't send this error, so its frames always pass.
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
     * Vision is ignored while the robot is tilted more than this (pitch or roll), e.g. on the bump: the camera's
     * mounting position assumes the robot is flat.
     */
    public static final double MAX_TILT_DEG = 5;

    /**
     * A heading jump bigger than this between two loops is treated as a pose reset, and single-tag frames from
     * before it are dropped (they were solved with the old heading).
     */
    public static final double HEADING_RESET_JUMP_DEG = 30;

    /** The Limelight counts as disconnected after this long without a new frame. */
    public static final double LIMELIGHT_TIMEOUT_SECONDS = 0.5;

    /**
     * true = the Limelight searches only the part of the image around the tags it sees (see {@link LimelightCrop}),
     * which gives more frames per second. false = always the whole image. The crop in the Limelight web page must be
     * left fully open, or this does nothing.
     */
    public static final boolean CROP_FOLLOWS_TAGS = true;

    /** Limelight 2 field of view. */
    public static final double LIMELIGHT_FOV_X_DEG = 62.5;
    public static final double LIMELIGHT_FOV_Y_DEG = 48.9;

    /**
     * Free space kept on every side of the tags (1 = half the image). TUNE: if "Camera/limelight/Crop" keeps jumping
     * to the whole image while driving, raise it; lower it for more frames per second.
     */
    public static final double CROP_MARGIN = 0.25;

    /** While turning, the crop is widened by how far the tags move in this time (about camera latency + 2 loops). */
    public static final double CROP_LOOKAHEAD_SECONDS = 0.1;

    /** How often to look at the whole image for more tags. */
    public static final double CROP_FULL_FRAME_PERIOD_SECONDS = 0.5;

    /** How long the Limelight may take to use a new crop. */
    public static final double CROP_SETTLE_SECONDS = 0.03;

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
     * Where the Limelight is on the robot, in the Limelight's own convention: the same six numbers, with the same
     * signs, as "Camera Pose in Robot Space" in its web page. <b>Not</b> the WPILib convention: right is positive
     * here, left is positive in WPILib.
     *
     * @param forwardMeters forward from the robot center (negative = behind it)
     * @param rightMeters   right of the robot center (negative = left of it)
     * @param upMeters      up from the floor to the lens
     * @param rollDeg       roll, as in the web page
     * @param pitchDeg      pitch, as in the web page
     * @param yawDeg        yaw, as in the web page (0 = facing forward, 180 = facing backwards)
     */
    public record LimelightMount(double forwardMeters, double rightMeters, double upMeters,
                                 double rollDeg, double pitchDeg, double yawDeg) {
        /**
         * Gets the mount in the order the Limelight's "camerapose_robotspace_set" key wants.
         *
         * @return forward, right, up (meters), roll, pitch, yaw (degrees)
         */
        double[] toArray() {
            return new double[]{forwardMeters, rightMeters, upMeters, rollDeg, pitchDeg, yawDeg};
        }
    }

    /** The cameras: name, position on the robot and trust factors. The robot has one camera, a Limelight 2. */
    public enum CameraConstants {
        // TODO: measure the mount, then set LIMELIGHT_MOUNT_MEASURED to true. These zeros are placeholders.
        LIMELIGHT("limelight", new LimelightMount(0, 0, 0, 0, 0, 0), 0.2, 0.3);

        /** The Limelight's hostname, which is also its NetworkTables table (also used in log keys). */
        public final String cameraName;

        /** Base x/y standard deviation (grows with distance squared, see Vision.getStdDevs). */
        public final double xyStdFactor;

        /** Base heading standard deviation (multi-tag frames only). */
        public final double thetaStdFactor;

        /** Camera position and angles on the robot, sent to the Limelight when the code starts. */
        public final LimelightMount mount;

        CameraConstants(String name, LimelightMount mount, double xyStdFactor, double thetaStdFactor) {
            this.cameraName = name;
            this.mount = mount;
            this.xyStdFactor = xyStdFactor;
            this.thetaStdFactor = thetaStdFactor;
        }

        /**
         * Gets the camera name.
         *
         * @return the Limelight's name
         */
        @Override
        public String toString() {
            return cameraName;
        }
    }
}
