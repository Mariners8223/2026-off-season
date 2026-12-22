package frc.robot.subsystems.Vision;

import java.util.ArrayList;
import java.util.LinkedHashSet;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.NetworkTablesJNI;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.TimestampedDoubleArray;
import frc.robot.subsystems.Vision.VisionConstants.CameraConstants;

/**
 * A Limelight running Limelight OS, read over NetworkTables. The Limelight solves every frame twice: MegaTag1 (tags
 * only) and MegaTag2 (tags + the robot heading we send it). Frames with 2 or more tags use MegaTag1, because its
 * heading is measured and can correct ours. Frames with one tag use MegaTag2, which has no mirrored "flip". Each
 * frame is used once, never both solves.
 * <p>
 * It also moves the Limelight's crop so it follows the tags (see {@link LimelightCrop}).
 */
public class VisionIOLimelight implements VisionIO {
    // Indexes in the "botpose" arrays: x, y, z (meters), roll, pitch, yaw (degrees), then these.
    private static final int LATENCY_MS_INDEX = 6;
    private static final int TAG_COUNT_INDEX = 7;
    private static final int AVERAGE_DISTANCE_INDEX = 9;
    /** After the first 11 values there are 7 per tag: id, tx, ty, area, camera distance, robot distance, ambiguity. */
    static final int FIRST_TAG_INDEX = 11;
    static final int VALUES_PER_TAG = 7;
    static final int TAG_X_OFFSET = 1;
    static final int TAG_Y_OFFSET = 2;
    static final int TAG_CAMERA_DISTANCE_OFFSET = 4;
    private static final int TAG_AMBIGUITY_OFFSET = 6;

    private final NetworkTableInstance networkTables;

    /** Goes up by one every frame, so it stops changing when the Limelight is off or unplugged. */
    private final DoubleSubscriber heartbeatSubscriber;
    private final DoubleArraySubscriber megaTag1Subscriber;
    private final DoubleArraySubscriber megaTag2Subscriber;
    private final DoubleArrayPublisher headingPublisher;

    /** Kept as a field: NetworkTables drops the value if its publisher is closed. */
    private final DoubleArrayPublisher mountPublisher;

    private final DoubleArrayPublisher cropPublisher;
    private final LimelightCrop crop = new LimelightCrop();

    /** The heading given on the previous loop (null before the first), and when it was measured (FPGA seconds). */
    private Rotation2d lastHeading = null;
    private double lastHeadingTime = 0;

    /** How fast the heading changes (radians per second). */
    private double yawRateRadPerSec = 0;

    /** MegaTag2 frames taken up to this time (FPGA seconds) were solved with a heading that isn't valid anymore. */
    private double headingValidAfterSeconds = Double.NEGATIVE_INFINITY;

    /**
     * Connects to the Limelight on the robot's NetworkTables and sends it its mounting position.
     *
     * @param cameraConstants the Limelight's name and position on the robot
     */
    public VisionIOLimelight(CameraConstants cameraConstants) {
        this(cameraConstants, NetworkTableInstance.getDefault());
    }

    /**
     * Connects to the Limelight on the given NetworkTables and sends it its mounting position. This overrides the
     * position in the Limelight web page.
     *
     * @param cameraConstants the Limelight's name and position on the robot
     * @param networkTables   the NetworkTables instance to use (tests use their own)
     */
    VisionIOLimelight(CameraConstants cameraConstants, NetworkTableInstance networkTables) {
        this.networkTables = networkTables;
        NetworkTable table = networkTables.getTable(cameraConstants.cameraName);

        // sendAll: keep every frame between two loops, not only the newest one.
        PubSubOption[] everyFrame = {PubSubOption.sendAll(true), PubSubOption.periodic(0.01)};

        heartbeatSubscriber = table.getDoubleTopic("hb").subscribe(0);
        megaTag1Subscriber =
                table.getDoubleArrayTopic("botpose_wpiblue").subscribe(new double[0], everyFrame);
        megaTag2Subscriber =
                table.getDoubleArrayTopic("botpose_orb_wpiblue").subscribe(new double[0], everyFrame);

        headingPublisher = table.getDoubleArrayTopic("robot_orientation_set").publish();
        mountPublisher = table.getDoubleArrayTopic("camerapose_robotspace_set").publish();
        mountPublisher.set(cameraConstants.mount.toArray());
        cropPublisher = table.getDoubleArrayTopic("crop").publish();
        cropPublisher.set(crop.get());
    }

    /**
     * Sends the heading to the Limelight right away (MegaTag2 solves with the newest one it has). A jump bigger than
     * {@link VisionConstants#HEADING_RESET_JUMP_DEG} is a pose reset: MegaTag2 frames from before it are dropped,
     * because they were solved with the old heading.
     *
     * @param timestampSeconds when the heading was measured (FPGA seconds)
     * @param fieldHeading     the robot's field heading
     */
    @Override
    public void addHeadingData(double timestampSeconds, Rotation2d fieldHeading) {
        if (lastHeading != null) {
            Rotation2d change = fieldHeading.minus(lastHeading);
            double seconds = timestampSeconds - lastHeadingTime;

            if (Math.abs(change.getDegrees()) > VisionConstants.HEADING_RESET_JUMP_DEG) {
                headingValidAfterSeconds = timestampSeconds;
            } else if (seconds > 0) {
                yawRateRadPerSec = change.getRadians() / seconds;
            }
        }
        lastHeading = fieldHeading;
        lastHeadingTime = timestampSeconds;

        // Yaw, yaw rate, pitch, pitch rate, roll, roll rate. The Limelight only needs the yaw.
        headingPublisher.set(new double[]{fieldHeading.getDegrees(), 0, 0, 0, 0, 0});
        networkTables.flush();
    }

    /**
     * Reads every new frame, and the IDs of every tag seen this loop (no duplicates), then moves the crop. When
     * disconnected: one empty frame, no IDs, and the crop is opened.
     *
     * @param inputs the inputs to fill
     */
    @Override
    public void update(VisionInputsAutoLogged inputs) {
        double secondsSinceHeartbeat = (NetworkTablesJNI.now() - heartbeatSubscriber.getLastChange()) * 1e-6;
        inputs.isConnected = heartbeatSubscriber.exists()
                && secondsSinceHeartbeat < VisionConstants.LIMELIGHT_TIMEOUT_SECONDS;

        // Read even when disconnected, so old frames don't wait in the queue.
        TimestampedDoubleArray[] megaTag1Samples = megaTag1Subscriber.readQueue();
        TimestampedDoubleArray[] megaTag2Samples = megaTag2Subscriber.readQueue();

        updateCrop(inputs.isConnected, megaTag1Samples);
        inputs.crop = crop.get();

        if (!inputs.isConnected) {
            inputs.visionFrames = EMPTY_FRAME;
            inputs.targetIDs = new int[0];
            return;
        }

        ArrayList<VisionFrame> frames = new ArrayList<>();
        LinkedHashSet<Integer> targetIDs = new LinkedHashSet<>();

        for (TimestampedDoubleArray sample : megaTag1Samples) {
            addTagIDs(sample.value, targetIDs);
            if (getTagCount(sample.value) >= 2) {
                frames.add(toFrame(sample.value, sample.timestamp, EstimationType.MULTIPLE_TARGETS));
            }
        }
        for (TimestampedDoubleArray sample : megaTag2Samples) {
            if (getTagCount(sample.value) != 1) continue;

            VisionFrame frame = toFrame(sample.value, sample.timestamp, EstimationType.SINGLE_TARGET);
            if (frame.timeStamp() > headingValidAfterSeconds) frames.add(frame);
        }

        inputs.visionFrames = frames.toArray(new VisionFrame[0]);
        inputs.targetIDs = targetIDs.stream().mapToInt(Integer::intValue).toArray();
    }

    /**
     * Moves the crop to the tags in the newest frame and sends it. Keeps it as it is when no frame came this loop.
     *
     * @param isConnected     false opens the crop, so the Limelight searches the whole image when it comes back
     * @param megaTag1Samples this loop's frames, oldest first
     */
    private void updateCrop(boolean isConnected, TimestampedDoubleArray[] megaTag1Samples) {
        // The frames' own clock, so the crop's times can be compared with theirs.
        double now = NetworkTablesJNI.now() * 1e-6;

        if (!isConnected || !VisionConstants.CROP_FOLLOWS_TAGS) {
            crop.open(now);
        } else if (megaTag1Samples.length > 0) {
            TimestampedDoubleArray newest = megaTag1Samples[megaTag1Samples.length - 1];
            double latencySeconds = newest.value.length > LATENCY_MS_INDEX ? newest.value[LATENCY_MS_INDEX] * 1e-3 : 0;
            crop.update(newest.value, newest.timestamp * 1e-6 - latencySeconds, now, yawRateRadPerSec);
        }

        cropPublisher.set(crop.get());
        networkTables.flush();
    }

    /**
     * Gets how many tags a botpose array was solved from.
     *
     * @param botpose the array from the Limelight
     * @return the tag count (0 if the array is empty or too short)
     */
    private static int getTagCount(double[] botpose) {
        return botpose.length >= FIRST_TAG_INDEX ? (int) botpose[TAG_COUNT_INDEX] : 0;
    }

    /**
     * Adds the IDs of the tags in a botpose array to a set.
     *
     * @param botpose   the array from the Limelight
     * @param targetIDs the set to add to
     */
    private static void addTagIDs(double[] botpose, LinkedHashSet<Integer> targetIDs) {
        for (int i = FIRST_TAG_INDEX; i + VALUES_PER_TAG <= botpose.length; i += VALUES_PER_TAG) {
            targetIDs.add((int) botpose[i]);
        }
    }

    /**
     * Turns a botpose array into a frame. The Limelight sends no reprojection error, so it is always 0 here and
     * multi-tag frames are only checked by height, field position and distance.
     *
     * @param botpose          the array from the Limelight (at least {@link #FIRST_TAG_INDEX} values)
     * @param timestampMicros  when the array arrived (microseconds; the same clock as the FPGA on the roboRIO)
     * @param estimationType   single tag (MegaTag2) or multi-tag (MegaTag1)
     * @return the frame
     */
    private static VisionFrame toFrame(double[] botpose, long timestampMicros, EstimationType estimationType) {
        double latencySeconds = botpose[LATENCY_MS_INDEX] * 1e-3;

        // The first tag's ambiguity. 1 (always rejected) for a single tag that came without its details.
        int ambiguityIndex = FIRST_TAG_INDEX + TAG_AMBIGUITY_OFFSET;
        double ambiguity = botpose.length > ambiguityIndex ? botpose[ambiguityIndex] : 1;

        return new VisionFrame(
                true,
                timestampMicros * 1e-6 - latencySeconds,
                latencySeconds,
                new Pose3d(botpose[0], botpose[1], botpose[2], new Rotation3d(
                        Units.degreesToRadians(botpose[3]),
                        Units.degreesToRadians(botpose[4]),
                        Units.degreesToRadians(botpose[5]))),
                estimationType == EstimationType.MULTIPLE_TARGETS ? 0 : ambiguity,
                0,
                estimationType,
                botpose[AVERAGE_DISTANCE_INDEX],
                getTagCount(botpose)
        );
    }
}
