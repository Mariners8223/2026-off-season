package frc.robot.subsystems.Vision;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.RobotType;
import frc.robot.subsystems.Vision.VisionConstants.CameraConstants;

/**
 * AprilTag vision. Every loop it reads each camera, throws out bad frames and sends the good ones to the pose
 * estimator with standard deviations (how much to trust them).
 * <p>
 * Vision never resets the pose or the gyro; it only feeds the Kalman filter. Multi-tag frames correct the heading
 * slowly, single-tag frames are solved with the robot's own heading and give no heading of their own. (An earlier
 * version reset the pose and gyro from vision, so one bad frame could leave the heading wrong for the whole match.)
 * The pose is only reset at known moments: the auto start pose and the driver's reset-heading button.
 */
public class Vision extends SubsystemBase {
    private final HashMap<VisionCamera, Alert> disconnectedAlerts = new HashMap<>();

    private final VisionCamera[] cameras;

    /** Where accepted measurements go. */
    private final VisionConsumer poseConsumer;

    /** The fused robot pose; its heading is used for single-tag solves. */
    private final Supplier<Pose2d> robotPoseSupplier;
    private final DoubleSupplier yawRateDegPerSecSupplier;
    private final DoubleSupplier tiltDegSupplier;
    private final DoubleSupplier secondsSinceOdometryUntrustedSupplier;

    /** Capture time of the last accepted multi-tag frame. */
    private double lastGoodMultiTagTime = Double.NEGATIVE_INFINITY;
    private boolean poseConfident = false;

    /**
     * Creates vision. With {@link VisionConstants#VISION_ENABLED} false, no cameras are created.
     *
     * @param poseConsumer                          where accepted measurements go (DriveBase::addVisionMeasurement)
     * @param robotPoseSupplier                     the fused robot pose (DriveBase::getPose)
     * @param yawRateDegPerSecSupplier              the robot yaw rate in deg/s (sign doesn't matter)
     * @param tiltDegSupplier                       the robot tilt in degrees, max of |pitch| and |roll|
     * @param secondsSinceOdometryUntrustedSupplier seconds since the last collision / wheel slip
     */
    public Vision(VisionConsumer poseConsumer, Supplier<Pose2d> robotPoseSupplier,
                  DoubleSupplier yawRateDegPerSecSupplier, DoubleSupplier tiltDegSupplier,
                  DoubleSupplier secondsSinceOdometryUntrustedSupplier) {

        int numOfCameras = VisionConstants.VISION_ENABLED ? CameraConstants.values().length : 0;

        cameras = new VisionCamera[numOfCameras];

        CameraConstants[] constants = CameraConstants.values();

        for (int i = 0; i < numOfCameras; i++) {
            if (Constants.ROBOT_TYPE != RobotType.REPLAY)
                cameras[i] = new VisionCamera(constants[i], VisionConstants.FIELD_LAYOUT);
            else cameras[i] = new VisionCamera(constants[i]);

            disconnectedAlerts.put(cameras[i], new Alert(cameras[i].cameraName + " Disconnected", AlertType.kWarning));
        }

        this.poseConsumer = poseConsumer;
        this.robotPoseSupplier = robotPoseSupplier;
        this.yawRateDegPerSecSupplier = yawRateDegPerSecSupplier;
        this.tiltDegSupplier = tiltDegSupplier;
        this.secondsSinceOdometryUntrustedSupplier = secondsSinceOdometryUntrustedSupplier;
    }

    /**
     * Runs every camera: gives it the heading, reads its frames, rejects bad ones, sends the rest to the pose
     * estimator and logs everything. Does nothing with vision off.
     */
    @Override
    public void periodic() {
        Logger.recordOutput("Vision/Enabled", VisionConstants.VISION_ENABLED);
        if (!VisionConstants.VISION_ENABLED) {
            return;
        }

        ArrayList<Pose3d> allAcceptedPoses = new ArrayList<>();
        ArrayList<Pose3d> allRejectedPoses = new ArrayList<>();

        // The single-tag solve looks up the heading at each frame's time, so the buffer must be up to date.
        double now = Timer.getFPGATimestamp();
        var heading = robotPoseSupplier.get().getRotation();

        double yawRate = Math.abs(yawRateDegPerSecSupplier.getAsDouble());
        double tilt = Math.abs(tiltDegSupplier.getAsDouble());
        Logger.recordOutput("Vision/Yaw Rate deg per sec", yawRate);
        Logger.recordOutput("Vision/Tilt deg", tilt);

        boolean odometryUntrusted = secondsSinceOdometryUntrustedSupplier.getAsDouble()
                < VisionConstants.ODOMETRY_UNTRUSTED_TIME_SECONDS;
        Logger.recordOutput("Vision/Odometry Untrusted", odometryUntrusted);

        for (VisionCamera camera : cameras) {
            camera.camera.addHeadingData(now, heading);
            camera.update();
            camera.log();

            SmartDashboard.putBoolean(camera.cameraName + " is connected", camera.inputs.isConnected);
            disconnectedAlerts.get(camera).set(!camera.inputs.isConnected);

            ArrayList<Pose3d> acceptedPoses = new ArrayList<>();
            ArrayList<Pose3d> rejectedPoses = new ArrayList<>();
            ArrayList<Translation3d> targetLocations = new ArrayList<>();
            ArrayList<String> rejectionReasons = new ArrayList<>();

            for (int i = 0; i < camera.inputs.targetIDs.length; i++) {
                Optional<Pose3d> targetPose = VisionConstants.FIELD_LAYOUT.getTagPose(camera.inputs.targetIDs[i]);

                targetPose.ifPresent(pose3d -> targetLocations.add(pose3d.getTranslation()));
            }

            Logger.recordOutput("Vision/" + camera.cameraName + "/Target Locations",
                    targetLocations.toArray(new Translation3d[0]));

            for (VisionIO.VisionFrame frame : camera.inputs.visionFrames) {
                if (!frame.hasTarget() || frame.tagCount() <= 0) continue;

                String reason = getRejectionReason(frame, yawRate, tilt);

                if (reason != null) {
                    rejectedPoses.add(frame.robotPose());
                    rejectionReasons.add(reason);
                    continue;
                }

                var stdDevs = getStdDevs(frame.averageTargetDistance(), frame.tagCount(), frame.estimationType(),
                        camera, odometryUntrusted);

                poseConsumer.accept(frame.robotPose().toPose2d(), frame.timeStamp(), stdDevs);

                acceptedPoses.add(frame.robotPose());
                if (frame.estimationType() == VisionIO.EstimationType.MULTIPLE_TARGETS && frame.tagCount() >= 2)
                    lastGoodMultiTagTime = Math.max(lastGoodMultiTagTime, frame.timeStamp());

                Logger.recordOutput("Vision/" + camera.cameraName + "/Last Std Devs", stdDevs.getData());
                Logger.recordOutput("Vision/" + camera.cameraName + "/Last Reprojection Error",
                        frame.reprojectionError());
            }

            allAcceptedPoses.addAll(acceptedPoses);
            allRejectedPoses.addAll(rejectedPoses);

            Logger.recordOutput("Vision/" + camera.cameraName + "/Accepted Poses", acceptedPoses.toArray(new Pose3d[0]));
            Logger.recordOutput("Vision/" + camera.cameraName + "/Rejected Poses", rejectedPoses.toArray(new Pose3d[0]));
            Logger.recordOutput("Vision/" + camera.cameraName + "/Rejected Reason",
                    rejectionReasons.toArray(new String[0]));
        }
        Logger.recordOutput("Vision/All Accepted", allAcceptedPoses.toArray(new Pose3d[0]));
        Logger.recordOutput("Vision/All Rejected", allRejectedPoses.toArray(new Pose3d[0]));

        updatePoseConfidence(now);
    }

    /**
     * Decides whether the pose is good enough to shoot by: a good multi-tag frame was accepted in the last
     * {@link VisionConstants#POSE_CONFIDENT_TIME_SECONDS}, and no collision / wheel slip happened after it.
     *
     * @param now the current FPGA time (seconds)
     */
    private void updatePoseConfidence(double now) {
        double lastOdometryUntrustedTime = now - secondsSinceOdometryUntrustedSupplier.getAsDouble();
        double secondsSinceGoodMultiTag = now - lastGoodMultiTagTime;

        poseConfident = secondsSinceGoodMultiTag < VisionConstants.POSE_CONFIDENT_TIME_SECONDS
                && lastGoodMultiTagTime > lastOdometryUntrustedTime;

        Logger.recordOutput("Vision/Pose Confident", poseConfident);
        Logger.recordOutput("Vision/Seconds Since Good Multi-Tag", Math.min(secondsSinceGoodMultiTag, 999));
    }

    /**
     * Checks whether the pose is good enough to aim and shoot by (used by ShotReadiness in teleop, shown on Elastic).
     *
     * @return true if confident, and always true when vision is turned off (so shooting isn't blocked forever)
     */
    public boolean isPoseConfident() {
        return !VisionConstants.VISION_ENABLED || poseConfident;
    }

    /**
     * Checks whether vision is on.
     *
     * @return {@link VisionConstants#VISION_ENABLED}
     */
    public boolean isEnabled() {
        return VisionConstants.VISION_ENABLED;
    }

    /**
     * Runs every rejection check, cheapest first. There is deliberately no "too far from the current pose" check:
     * that kind of check locks a robot out for good once its pose is wrong. Std devs are scaled instead.
     *
     * @param frame            the frame to check
     * @param yawRateDegPerSec the robot yaw rate (absolute, deg/s)
     * @param tiltDeg          the robot tilt (absolute, degrees)
     * @return null if the frame is good, otherwise a short reason for the log
     */
    private String getRejectionReason(VisionIO.VisionFrame frame, double yawRateDegPerSec, double tiltDeg) {
        if (frame.estimationType() == null) return "No Estimation Type";

        if (yawRateDegPerSec > VisionConstants.MAX_YAW_RATE_DEG_PER_SEC) return "Spinning Too Fast";

        if (tiltDeg > VisionConstants.MAX_TILT_DEG) return "Robot Tilted";

        if (!checkPoseLocation(frame.robotPose(), frame.estimationType())) return "Invalid Location";

        if (!checkSolveQuality(frame)) return frame.estimationType() == VisionIO.EstimationType.MULTIPLE_TARGETS
                ? "High Reprojection Error" : "High Ambiguity";

        if (!checkDistance(frame.averageTargetDistance(), frame.estimationType())) return "Distance from Tag";

        return null;
    }

    /**
     * Checks that the pose is on the field and, for multi-tag, near the floor (the single-tag solve always gives
     * z = 0, so its height means nothing).
     *
     * @param pose           the robot pose from the frame
     * @param estimationType single tag or multi-tag
     * @return true if the pose is possible
     */
    private boolean checkPoseLocation(Pose3d pose, VisionIO.EstimationType estimationType) {
        double poseX = pose.getX();
        double poseY = pose.getY();
        double poseZ = pose.getZ();

        if (poseX >= VisionConstants.FIELD_LAYOUT.getFieldLength() || poseX < 0) return false;
        if (poseY >= VisionConstants.FIELD_LAYOUT.getFieldWidth() || poseY < 0) return false;

        if (estimationType == VisionIO.EstimationType.MULTIPLE_TARGETS)
            return !(Math.abs(poseZ) > VisionConstants.MAX_HEIGHT_DEVIATION_METERS);
        return true;
    }

    /**
     * Checks the solve quality: reprojection error for multi-tag (its ambiguity is always 0), ambiguity for
     * single tag.
     *
     * @param frame the frame to check
     * @return true if the quality is good enough
     */
    private boolean checkSolveQuality(VisionIO.VisionFrame frame) {
        if (frame.estimationType() == VisionIO.EstimationType.MULTIPLE_TARGETS) {
            return frame.reprojectionError() <= VisionConstants.MAX_MULTI_REPROJECTION_ERROR_PIXELS;
        }
        return frame.poseAmbiguity() <= VisionConstants.MAX_SINGLE_AMBIGUITY;
    }

    /**
     * Checks that the tags are not too far.
     *
     * @param distance       the average distance to the tags (meters)
     * @param estimationType single tag or multi-tag (each has its own limit)
     * @return true if close enough (false if the type is null)
     */
    private boolean checkDistance(double distance, VisionIO.EstimationType estimationType) {
        if (estimationType == null) {
            return false;
        }
        return distance <= estimationType.getMaxDistance();
    }

    /**
     * Calculates how much to trust a frame: factor * distance^2 / tagCount (like the AdvantageKit template).
     * Multi-tag is trusted more; single tag gives no heading (it was solved with our own heading). Right after a
     * collision / wheel slip, x/y is trusted more.
     *
     * @param averageTagDistance the average distance to the tags (meters)
     * @param tagCount           the number of tags used in the solve
     * @param estimationType     single tag or multi-tag
     * @param camera             the camera (for its trust factors)
     * @param odometryUntrusted  true right after a collision / wheel slip
     * @return the x, y (meters) and heading (radians) standard deviations
     */
    private Matrix<N3, N1> getStdDevs(double averageTagDistance, int tagCount, VisionIO.EstimationType estimationType,
                                      VisionCamera camera, boolean odometryUntrusted) {
        double stdDevFactor = Math.pow(averageTagDistance, 2.0) / tagCount;

        double linearStdDev = camera.constants.xyStdFactor * stdDevFactor;
        double angularStdDev = camera.constants.thetaStdFactor * stdDevFactor;
        if (estimationType == VisionIO.EstimationType.MULTIPLE_TARGETS) {
            linearStdDev *= VisionConstants.MULTI_TAG_STD_DEV_FACTOR;
            angularStdDev *= VisionConstants.MULTI_TAG_STD_DEV_FACTOR;
        } else {
            angularStdDev = Double.POSITIVE_INFINITY;
        }

        if (odometryUntrusted) linearStdDev *= VisionConstants.ODOMETRY_UNTRUSTED_STD_DEV_FACTOR;

        return VecBuilder.fill(linearStdDev, linearStdDev, angularStdDev);
    }

    /** Receives accepted vision measurements (DriveBase::addVisionMeasurement). */
    @FunctionalInterface
    public interface VisionConsumer {
        /**
         * Receives one measurement.
         *
         * @param pose      the robot pose from the frame
         * @param timeStamp when the frame was taken (FPGA seconds)
         * @param stdDevs   x, y (meters) and heading (radians) standard deviations
         */
        void accept(Pose2d pose, double timeStamp, Matrix<N3, N1> stdDevs);
    }

    /** One camera: its IO, its logged inputs and its constants. */
    private static class VisionCamera {
        private final VisionIO camera;
        private final String cameraName;
        private final VisionInputsAutoLogged inputs;
        private final CameraConstants constants;

        /**
         * Creates the camera.
         *
         * @param camera     the IO
         * @param cameraName the name (for log keys)
         * @param constants  the camera's constants
         */
        VisionCamera(VisionIO camera, String cameraName, CameraConstants constants) {
            this.camera = camera;
            this.cameraName = cameraName;
            this.inputs = new VisionInputsAutoLogged();
            this.constants = constants;
        }

        /**
         * Creates a real PhotonVision camera.
         *
         * @param constants   the camera's constants
         * @param fieldLayout the AprilTag layout
         */
        VisionCamera(CameraConstants constants, AprilTagFieldLayout fieldLayout) {
            this(new VisionIOPhoton(constants, fieldLayout), constants.cameraName, constants);
        }

        /**
         * Creates a replay camera (the IO does nothing, the inputs come from the log).
         *
         * @param constants the camera's constants
         */
        VisionCamera(CameraConstants constants) {
            this(new VisionIO() {
                @Override
                public void update(VisionInputsAutoLogged inputs) {}
            }, constants.cameraName, constants);
        }

        /** Reads the camera. */
        void update() {
            camera.update(inputs);
        }

        /** Logs the inputs under "Camera/&lt;name&gt;". */
        void log() {
            Logger.processInputs("Camera/" + cameraName, inputs);
        }
    }
}
