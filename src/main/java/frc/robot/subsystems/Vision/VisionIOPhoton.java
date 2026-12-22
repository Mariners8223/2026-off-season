package frc.robot.subsystems.Vision;

import java.util.LinkedHashSet;
import java.util.Optional;

import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.RobotController;

/**
 * A PhotonVision camera. Each frame is solved with coprocessor multi-tag first; if there is no multi-tag result,
 * with the heading-aided single-tag trig solve (no mirrored "flip", like MegaTag2).
 * <p>
 * Not used now: the Limelight ({@link VisionIOLimelight}) replaced the PhotonVision camera.
 */
public class VisionIOPhoton implements VisionIO {
    private final PhotonCamera camera;
    private final PhotonPoseEstimator poseEstimator;

    /** The heading given on the previous loop (null before the first). */
    private Rotation2d lastHeading = null;

    /**
     * Connects to the camera.
     *
     * @param cameraName    the camera name in PhotonVision
     * @param robotToCamera the camera's position relative to the robot center on the floor
     * @param fieldLayout   the AprilTag layout
     */
    public VisionIOPhoton(String cameraName, Transform3d robotToCamera, AprilTagFieldLayout fieldLayout) {
        camera = new PhotonCamera(cameraName);

        poseEstimator = new PhotonPoseEstimator(fieldLayout, robotToCamera);
    }

    /**
     * Adds the heading to the estimator's buffer (the trig solve looks it up at each frame's time). A jump bigger
     * than {@link VisionConstants#HEADING_RESET_JUMP_DEG} is a pose reset: the buffer is cleared so older frames are
     * never solved with a mix of the old and new heading.
     *
     * @param timestampSeconds when the heading was measured (FPGA seconds)
     * @param fieldHeading     the robot's field heading
     */
    @Override
    public void addHeadingData(double timestampSeconds, Rotation2d fieldHeading) {
        if (lastHeading != null
                && Math.abs(fieldHeading.minus(lastHeading).getDegrees()) > VisionConstants.HEADING_RESET_JUMP_DEG) {
            poseEstimator.resetHeadingData(timestampSeconds, fieldHeading);
        } else {
            poseEstimator.addHeadingData(timestampSeconds, fieldHeading);
        }
        lastHeading = fieldHeading;
    }

    /**
     * Reads every unread result: one frame per result, and the IDs of every tag seen this loop (no duplicates).
     * When disconnected: one empty frame and no IDs.
     *
     * @param inputs the inputs to fill
     */
    @Override
    public void update(VisionInputsAutoLogged inputs) {
        inputs.isConnected = camera.isConnected();

        if (!inputs.isConnected) {
            inputs.visionFrames = EMPTY_FRAME;
            inputs.targetIDs = new int[0];
            return;
        }

        var results = camera.getAllUnreadResults();

        inputs.visionFrames = new VisionFrame[results.size()];

        LinkedHashSet<Integer> targetIDs = new LinkedHashSet<>();

        for (int i = 0; i < results.size(); i++) {
            inputs.visionFrames[i] = generateFrame(results.get(i));

            for (PhotonTrackedTarget target : results.get(i).getTargets()) {
                targetIDs.add(target.getFiducialId());
            }
        }

        inputs.targetIDs = targetIDs.stream().mapToInt(Integer::intValue).toArray();
    }

    /**
     * Solves one result into a frame: multi-tag (distance averaged over the tags used) or single tag (the best
     * target's ambiguity and distance).
     *
     * @param result the camera result
     * @return the frame, or an empty frame if there are no targets or no solve (e.g. no heading data yet)
     */
    private VisionFrame generateFrame(PhotonPipelineResult result) {
        if (!result.hasTargets()) {
            return EMPTY_FRAME[0];
        }

        Optional<EstimatedRobotPose> multiTagPose = poseEstimator.estimateCoprocMultiTagPose(result);

        if (multiTagPose.isPresent()) {
            var multiTag = result.getMultiTagResult().get();

            double distanceSum = 0;
            int distanceCount = 0;
            for (PhotonTrackedTarget target : result.getTargets()) {
                if (multiTag.fiducialIDsUsed.contains((short) target.getFiducialId())) {
                    distanceSum += target.getBestCameraToTarget().getTranslation().getNorm();
                    distanceCount++;
                }
            }
            int tagCount = multiTag.fiducialIDsUsed.size();
            double averageDistance = distanceCount > 0 ? distanceSum / distanceCount : Double.POSITIVE_INFINITY;

            return new VisionFrame(
                    true,
                    result.getTimestampSeconds(),
                    RobotController.getMeasureTime().in(Units.Seconds) - result.getTimestampSeconds(),
                    multiTagPose.get().estimatedPose,
                    multiTag.estimatedPose.ambiguity, // always 0 for multi-tag, only logged
                    multiTag.estimatedPose.bestReprojErr,
                    EstimationType.MULTIPLE_TARGETS,
                    averageDistance,
                    tagCount
            );
        }

        Optional<EstimatedRobotPose> singleTagPose = poseEstimator.estimatePnpDistanceTrigSolvePose(result);

        if (singleTagPose.isEmpty()) {
            // No heading data yet, or the tag is not in the field layout.
            return EMPTY_FRAME[0];
        }

        // The trig solve uses the best target, so its ambiguity and distance are the ones that matter.
        PhotonTrackedTarget bestTarget = result.getBestTarget();

        return new VisionFrame(
                true,
                result.getTimestampSeconds(),
                RobotController.getMeasureTime().in(Units.Seconds) - result.getTimestampSeconds(),
                singleTagPose.get().estimatedPose,
                bestTarget.getPoseAmbiguity(),
                0,
                EstimationType.SINGLE_TARGET,
                bestTarget.getBestCameraToTarget().getTranslation().getNorm(),
                1
        );
    }
}
