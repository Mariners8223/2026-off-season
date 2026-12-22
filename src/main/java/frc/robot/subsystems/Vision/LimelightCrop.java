package frc.robot.subsystems.Vision;

import edu.wpi.first.math.MathUtil;

/**
 * Decides which part of the image the Limelight searches. Around the tags it saw last, so frames are faster, with
 * room for them to move. The whole image when it sees no tags, and for a moment every
 * {@link VisionConstants#CROP_FULL_FRAME_PERIOD_SECONDS}: tags outside the crop are invisible, so without that it
 * would stay on one tag and never find the second one that multi-tag needs.
 * <p>
 * A crop is {x min, x max, y min, y max}, each from -1 to 1, where 0 is the middle of the image.
 */
class LimelightCrop {
    /** From a tag's center to its corner (the tag's black square is 6.5 in wide). */
    private static final double TAG_CENTER_TO_CORNER_METERS = 0.1651 / 2 * Math.sqrt(2);

    /** The edge of the image, as the tangent of its angle from the middle. Turns angles into crop units. */
    private static final double HALF_WIDTH_TAN = Math.tan(Math.toRadians(VisionConstants.LIMELIGHT_FOV_X_DEG / 2));
    private static final double HALF_HEIGHT_TAN = Math.tan(Math.toRadians(VisionConstants.LIMELIGHT_FOV_Y_DEG / 2));

    /** The crop now, or null for the whole image. */
    private double[] tagCrop = null;

    /** When the crop was last opened to the whole image (seconds). */
    private double openedTime = Double.NEGATIVE_INFINITY;

    /** When a frame of the whole image last arrived (seconds). */
    private double lastFullFrameTime = Double.NEGATIVE_INFINITY;

    /**
     * Gets the crop to send to the Limelight.
     *
     * @return x min, x max, y min, y max (-1 to 1)
     */
    double[] get() {
        return tagCrop == null ? new double[]{-1, 1, -1, 1} : tagCrop.clone();
    }

    /**
     * Opens the crop to the whole image.
     *
     * @param nowSeconds the current time
     */
    void open(double nowSeconds) {
        if (tagCrop != null) openedTime = nowSeconds;
        tagCrop = null;
    }

    /**
     * Moves the crop using the newest frame. All times must be from the same clock.
     *
     * @param botpose          the frame's botpose array (its layout is in {@link VisionIOLimelight})
     * @param captureSeconds   when the frame was taken
     * @param nowSeconds       the current time
     * @param yawRateRadPerSec how fast the robot turns (sign doesn't matter)
     */
    void update(double[] botpose, double captureSeconds, double nowSeconds, double yawRateRadPerSec) {
        double[] newCrop = cropAroundTags(botpose, Math.abs(yawRateRadPerSec));
        if (newCrop == null) {
            open(nowSeconds);
            return;
        }

        if (tagCrop == null) {
            // Frames taken before the Limelight got the "open" may still be cropped. Wait for one that isn't.
            if (captureSeconds < openedTime + VisionConstants.CROP_SETTLE_SECONDS) return;
            lastFullFrameTime = nowSeconds;
        } else if (nowSeconds - lastFullFrameTime > VisionConstants.CROP_FULL_FRAME_PERIOD_SECONDS) {
            open(nowSeconds);
            return;
        }
        tagCrop = newCrop;
    }

    /**
     * Calculates the crop that holds every tag in a frame, plus the margin.
     *
     * @param botpose          the frame's botpose array
     * @param yawRateRadPerSec how fast the robot turns (absolute); turning moves the tags sideways, so it widens x
     * @return the crop, or null if the frame has no tags
     */
    private static double[] cropAroundTags(double[] botpose, double yawRateRadPerSec) {
        double xMin = 1, xMax = -1, yMin = 1, yMax = -1;
        boolean hasTags = false;

        for (int i = VisionIOLimelight.FIRST_TAG_INDEX; i + VisionIOLimelight.VALUES_PER_TAG <= botpose.length;
                i += VisionIOLimelight.VALUES_PER_TAG) {
            double distance = botpose[i + VisionIOLimelight.TAG_CAMERA_DISTANCE_OFFSET];
            if (distance <= 0) continue;
            hasTags = true;

            double x = Math.tan(Math.toRadians(botpose[i + VisionIOLimelight.TAG_X_OFFSET])) / HALF_WIDTH_TAN;
            double y = Math.tan(Math.toRadians(botpose[i + VisionIOLimelight.TAG_Y_OFFSET])) / HALF_HEIGHT_TAN;
            double halfWidth = TAG_CENTER_TO_CORNER_METERS / distance / HALF_WIDTH_TAN;
            double halfHeight = TAG_CENTER_TO_CORNER_METERS / distance / HALF_HEIGHT_TAN;

            xMin = Math.min(xMin, x - halfWidth);
            xMax = Math.max(xMax, x + halfWidth);
            yMin = Math.min(yMin, y - halfHeight);
            yMax = Math.max(yMax, y + halfHeight);
        }
        if (!hasTags) return null;

        double yMargin = VisionConstants.CROP_MARGIN;
        double xMargin = yMargin + yawRateRadPerSec * VisionConstants.CROP_LOOKAHEAD_SECONDS / HALF_WIDTH_TAN;
        return new double[]{
                MathUtil.clamp(xMin - xMargin, -1, 1), MathUtil.clamp(xMax + xMargin, -1, 1),
                MathUtil.clamp(yMin - yMargin, -1, 1), MathUtil.clamp(yMax + yMargin, -1, 1)};
    }
}
