package frc.robot.subsystems.Vision;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.NetworkTablesJNI;
import edu.wpi.first.networktables.PubSubOption;
import frc.robot.subsystems.Vision.VisionConstants.CameraConstants;

/** Plays the Limelight's side of NetworkTables and checks what the robot side reads and sends. */
class VisionIOLimelightTest {
    private NetworkTableInstance networkTables;
    private NetworkTable table;
    private DoublePublisher heartbeat;
    private DoubleArrayPublisher megaTag1;
    private DoubleArrayPublisher megaTag2;
    private VisionIOLimelight limelight;
    private final VisionInputsAutoLogged inputs = new VisionInputsAutoLogged();

    /** Makes a NetworkTables instance of its own for each test, with a fake Limelight in it. */
    @BeforeEach
    void setUp() {
        networkTables = NetworkTableInstance.create();
        table = networkTables.getTable("limelight");
        heartbeat = table.getDoubleTopic("hb").publish();
        PubSubOption sendAll = PubSubOption.sendAll(true);
        megaTag1 = table.getDoubleArrayTopic("botpose_wpiblue").publish(sendAll);
        megaTag2 = table.getDoubleArrayTopic("botpose_orb_wpiblue").publish(sendAll);
        limelight = new VisionIOLimelight(CameraConstants.LIMELIGHT, networkTables);
    }

    /** Closes the test's NetworkTables. */
    @AfterEach
    void tearDown() {
        networkTables.close();
    }

    /**
     * Builds a botpose array at (3, 4, 0.05), roll 1, pitch 2, yaw 90 degrees, 40 ms latency, 2.5 m from the tags.
     *
     * @param tagIDs the tags seen (each with an ambiguity of 0.2)
     * @return the array in the Limelight's layout
     */
    private static double[] botpose(int... tagIDs) {
        double[] value = new double[11 + 7 * tagIDs.length];
        double[] start = {3, 4, 0.05, 1, 2, 90, 40, tagIDs.length, 0.5, 2.5, 0.3};
        System.arraycopy(start, 0, value, 0, start.length);
        for (int i = 0; i < tagIDs.length; i++) {
            value[11 + 7 * i] = tagIDs[i];
            value[17 + 7 * i] = 0.2;
        }
        return value;
    }

    /** Two tags: the MegaTag1 solve is used, once, with every value in the right place and unit. */
    @Test
    void multiTagUsesMegaTag1() {
        heartbeat.set(1);
        long sentMicros = NetworkTablesJNI.now();
        megaTag1.set(botpose(9, 10), sentMicros);
        megaTag2.set(botpose(9, 10), sentMicros);
        limelight.update(inputs);

        assertTrue(inputs.isConnected);
        assertArrayEquals(new int[]{9, 10}, inputs.targetIDs);
        assertEquals(1, inputs.visionFrames.length);

        VisionIO.VisionFrame frame = inputs.visionFrames[0];
        assertEquals(VisionIO.EstimationType.MULTIPLE_TARGETS, frame.estimationType());
        assertEquals(2, frame.tagCount());
        assertEquals(sentMicros * 1e-6 - 0.040, frame.timeStamp(), 1e-6);
        assertEquals(0.040, frame.latency(), 1e-9);
        assertEquals(2.5, frame.averageTargetDistance(), 1e-9);
        assertEquals(3, frame.robotPose().getX(), 1e-9);
        assertEquals(4, frame.robotPose().getY(), 1e-9);
        assertEquals(0.05, frame.robotPose().getZ(), 1e-9);
        assertEquals(90, frame.robotPose().toPose2d().getRotation().getDegrees(), 0.1);
    }

    /** One tag: the MegaTag2 solve is used, with the tag's ambiguity. */
    @Test
    void singleTagUsesMegaTag2() {
        heartbeat.set(1);
        megaTag1.set(botpose(9));
        megaTag2.set(botpose(9));
        limelight.update(inputs);

        assertEquals(1, inputs.visionFrames.length);
        assertEquals(VisionIO.EstimationType.SINGLE_TARGET, inputs.visionFrames[0].estimationType());
        assertEquals(0.2, inputs.visionFrames[0].poseAmbiguity(), 1e-9);
        assertArrayEquals(new int[]{9}, inputs.targetIDs);
    }

    /** Two frames between loops are both read, and nothing is read twice. */
    @Test
    void everyFrameIsReadOnce() {
        heartbeat.set(1);
        long now = NetworkTablesJNI.now();
        megaTag1.set(botpose(9, 10), now - 20_000);
        megaTag1.set(botpose(10, 11), now);
        limelight.update(inputs);
        assertEquals(2, inputs.visionFrames.length);

        limelight.update(inputs);
        assertEquals(0, inputs.visionFrames.length);
    }

    /** No tags: the Limelight still sends an array of zeros, which must not become a pose at the field corner. */
    @Test
    void noTagsGivesNoFrames() {
        heartbeat.set(1);
        megaTag1.set(new double[11]);
        megaTag2.set(new double[0]);
        limelight.update(inputs);

        assertTrue(inputs.isConnected);
        assertEquals(0, inputs.visionFrames.length);
    }

    /** Without a heartbeat, or with an old one, the camera is disconnected and its poses aren't used. */
    @Test
    void oldHeartbeatIsDisconnected() {
        limelight.update(inputs);
        assertFalse(inputs.isConnected);

        heartbeat.set(1, NetworkTablesJNI.now() - 2_000_000);
        megaTag1.set(botpose(9, 10));
        limelight.update(inputs);
        assertFalse(inputs.isConnected);
        assertFalse(inputs.visionFrames[0].hasTarget());
    }

    /** The heading goes out in degrees, and a heading reset drops single-tag frames taken before it. */
    @Test
    void headingIsSentAndResetDropsOldFrames() {
        DoubleArraySubscriber sentHeading =
                table.getDoubleArrayTopic("robot_orientation_set").subscribe(new double[0]);
        heartbeat.set(1);
        double now = NetworkTablesJNI.now() * 1e-6;

        limelight.addHeadingData(now - 0.02, Rotation2d.fromDegrees(0));
        limelight.addHeadingData(now, Rotation2d.fromDegrees(170));
        assertArrayEquals(new double[]{170, 0, 0, 0, 0, 0}, sentHeading.get(), 1e-9);

        // Taken 40 ms (the latency) before it was sent, so before the reset.
        megaTag2.set(botpose(9), (long) (now * 1e6) + 10_000);
        limelight.update(inputs);
        assertEquals(0, inputs.visionFrames.length);

        // A different tag, because NetworkTables drops a value equal to the last one.
        megaTag2.set(botpose(10), (long) (now * 1e6) + 60_000);
        limelight.update(inputs);
        assertEquals(1, inputs.visionFrames.length);
    }

    /** The crop starts open, closes around a tag, and opens again when the tag is lost. */
    @Test
    void cropIsSent() {
        DoubleArraySubscriber sentCrop = table.getDoubleArrayTopic("crop").subscribe(new double[0]);
        double[] wholeImage = {-1, 1, -1, 1};
        assertArrayEquals(wholeImage, sentCrop.get(), 1e-9);

        heartbeat.set(1);
        double[] oneTag = botpose(9);
        oneTag[15] = 2.5; // the distance from the camera
        megaTag1.set(oneTag);
        limelight.update(inputs);
        assertTrue(sentCrop.get()[0] > -0.5 && sentCrop.get()[1] < 0.5);
        assertArrayEquals(sentCrop.get(), inputs.crop, 1e-9);

        megaTag1.set(new double[11]);
        limelight.update(inputs);
        assertArrayEquals(wholeImage, sentCrop.get(), 1e-9);
    }

    /** The mounting position is sent when the code starts. */
    @Test
    void mountIsSent() {
        DoubleArraySubscriber sentMount =
                table.getDoubleArrayTopic("camerapose_robotspace_set").subscribe(new double[0]);
        assertArrayEquals(CameraConstants.LIMELIGHT.mount.toArray(), sentMount.get(), 1e-9);
        assertEquals(6, sentMount.get().length);
    }
}
