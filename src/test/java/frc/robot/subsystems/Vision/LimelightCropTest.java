package frc.robot.subsystems.Vision;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/** Checks where the crop goes and when it opens. Frames here arrive 40 ms after they are taken. */
class LimelightCropTest {
    private static final double[] WHOLE_IMAGE = {-1, 1, -1, 1};
    private static final double LATENCY = 0.04;

    private final LimelightCrop crop = new LimelightCrop();

    /**
     * Builds a frame with tags 3 m away.
     *
     * @param tagAngles x, y of each tag from the middle of the image (degrees)
     * @return the botpose array
     */
    private static double[] frame(double... tagAngles) {
        int tags = tagAngles.length / 2;
        double[] value = new double[11 + 7 * tags];
        for (int i = 0; i < tags; i++) {
            value[11 + 7 * i + 1] = tagAngles[2 * i];
            value[11 + 7 * i + 2] = tagAngles[2 * i + 1];
            value[11 + 7 * i + 4] = 3;
        }
        return value;
    }

    /**
     * Gives the crop one frame.
     *
     * @param now   when it arrives (seconds)
     * @param value the frame
     */
    private void receive(double now, double[] value) {
        crop.update(value, now - LATENCY, now, 0);
    }

    /** The crop is centered on the tag and moves with it. */
    @Test
    void followsTheTag() {
        receive(1.00, frame(0, 0));
        double[] middle = crop.get();
        assertEquals(0, middle[0] + middle[1], 1e-9);
        assertEquals(0, middle[2] + middle[3], 1e-9);
        assertTrue(middle[1] < 0.4 && middle[3] < 0.4, "the crop should be much smaller than the image");

        receive(1.05, frame(10, -5));
        double[] moved = crop.get();
        assertEquals(Math.tan(Math.toRadians(10)) / Math.tan(Math.toRadians(31.25)), (moved[0] + moved[1]) / 2, 1e-9);
        assertTrue(moved[2] + moved[3] < 0);
    }

    /** Every tag is inside, and the crop never leaves the image. */
    @Test
    void holdsEveryTag() {
        receive(1, frame(-28, 0, 15, 10));
        double[] both = crop.get();
        assertEquals(-1, both[0], 1e-9);
        assertTrue(both[1] > Math.tan(Math.toRadians(15)) / Math.tan(Math.toRadians(31.25)));
        assertTrue(both[1] < 1);
    }

    /** Losing the tags opens the crop at once. */
    @Test
    void opensWhenTagsAreLost() {
        receive(1.00, frame(0, 0));
        receive(1.05, frame());
        assertArrayEquals(WHOLE_IMAGE, crop.get());
    }

    /** The crop opens now and then, waits for a frame that really is the whole image, then finds the second tag. */
    @Test
    void looksForMoreTags() {
        receive(1.00, frame(0, 0));
        receive(1.45, frame(0, 0));
        assertTrue(crop.get()[1] < 1);

        receive(1.55, frame(0, 0));
        assertArrayEquals(WHOLE_IMAGE, crop.get());

        // Taken at 1.56, before the Limelight used the open crop.
        receive(1.60, frame(0, 0));
        assertArrayEquals(WHOLE_IMAGE, crop.get());

        receive(1.65, frame(0, 0, 20, 0));
        assertTrue(crop.get()[1] > Math.tan(Math.toRadians(20)) / Math.tan(Math.toRadians(31.25)));
        assertTrue(crop.get()[0] > -1);
    }

    /** Turning, either way, widens the crop sideways only. */
    @Test
    void turningWidensTheCrop() {
        receive(1, frame(0, 0));
        double[] still = crop.get();
        crop.update(frame(0, 0), 1.01, 1.05, -Math.PI / 2);
        double[] turning = crop.get();

        assertTrue(turning[1] > still[1] + 0.2);
        assertTrue(turning[0] < still[0] - 0.2);
        assertEquals(still[3], turning[3], 1e-9);
    }
}
