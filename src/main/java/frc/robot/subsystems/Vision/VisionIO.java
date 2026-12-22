package frc.robot.subsystems.Vision;

import org.littletonrobotics.junction.AutoLog;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;

/** Hardware layer of one camera. */
public interface VisionIO {
    /** A single "no target" frame. */
    VisionFrame[] EMPTY_FRAME = {
            new VisionFrame(false, -1, -1, new Pose3d(), 1, 0, EstimationType.SINGLE_TARGET, -1, 0)};

    /**
     * Reads the camera's new frames.
     *
     * @param inputs the inputs to fill
     */
    void update(VisionInputsAutoLogged inputs);

    /**
     * Gives the camera the robot's field heading, used to solve single-tag poses (PhotonVision's version of
     * MegaTag2). Called every loop before {@link #update}. Does nothing by default (replay).
     *
     * @param timestampSeconds when the heading was measured (FPGA seconds)
     * @param fieldHeading     the robot's field heading
     */
    default void addHeadingData(double timestampSeconds, Rotation2d fieldHeading) {}

    /**
     * One pose estimate from one camera frame.
     *
     * @param hasTarget             false for an empty frame
     * @param timeStamp             when the frame was taken (FPGA seconds)
     * @param latency               camera latency (seconds)
     * @param robotPose             the robot pose the frame gives
     * @param poseAmbiguity         single-tag ambiguity (0 to 1; always 0 for multi-tag)
     * @param reprojectionError     multi-tag RMS reprojection error (pixels)
     * @param estimationType        single tag or multi-tag
     * @param averageTargetDistance average distance to the tags used (meters)
     * @param tagCount              how many tags were used
     */
    record VisionFrame(
            boolean hasTarget,
            double timeStamp,
            double latency,
            Pose3d robotPose,
            double poseAmbiguity,
            double reprojectionError,
            EstimationType estimationType,
            double averageTargetDistance,
            int tagCount) {}

    /** How the pose was solved, with the max tag distance accepted for each. */
    enum EstimationType {
        SINGLE_TARGET(VisionConstants.MAX_DISTANCE_FROM_TARGET_SINGLE_METERS),
        MULTIPLE_TARGETS(VisionConstants.MAX_DISTANCE_FROM_TARGET_MULTI_METERS);

        private final double maxDistance;

        EstimationType(double maxDistance) {
            this.maxDistance = maxDistance;
        }

        /**
         * Gets the farthest accepted average tag distance.
         *
         * @return the max distance (meters)
         */
        public double getMaxDistance() {
            return maxDistance;
        }
    }

    /** Logged under "Camera/&lt;camera name&gt;". */
    @AutoLog
    class VisionInputs {
        boolean isConnected;
        VisionFrame[] visionFrames = new VisionFrame[0];
        int[] targetIDs = new int[0];
        /** The part of the image searched: x min, x max, y min, y max (-1 to 1). Empty if the camera has no crop. */
        double[] crop = new double[0];
    }
}
