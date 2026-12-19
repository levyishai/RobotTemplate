package frc.trigon.robot.poseestimation.apriltagcamera.io.photoncamera;

import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.photonvision.targeting.TargetCorner;

import java.util.Arrays;
import java.util.List;

/**
 * Flattens PhotonVision's raw april tag detections into plain arrays, so AdvantageKit can log them.
 * Logging the raw corners lets the pose estimation be replayed and calibrated from a log.
 */
public class TagFrameFlattener {
    public static final int
            CORNERS_PER_TAG = 4,
            VALUES_PER_TAG = CORNERS_PER_TAG * 2;

    /**
     * Flattens pipeline results to arrays, with one entry per frame in the frame arrays, and one entry per tag in the tag arrays.
     * Every frame is kept, including frames with no tags, so a log shows the camera's frame rate and any dropped frames.
     * Tags that do not have exactly 4 detected corners are left out.
     *
     * @param results the pipeline results, in the order they were received
     * @return the flattened frames
     */
    public static FlattenedTagFrames flatten(List<PhotonPipelineResult> results) {
        final int maximumTags = results.stream().mapToInt(result -> result.getTargets().size()).sum();
        final double[] frameTimestampsSeconds = new double[results.size()];
        final long[] frameSequenceIDs = new long[results.size()];
        final double[] frameSecondsSinceTimeSync = new double[results.size()];
        final int[] tagCountsPerFrame = new int[results.size()];
        final int[] tagIDs = new int[maximumTags];
        final double[] tagCornersPixels = new double[maximumTags * VALUES_PER_TAG];
        int tagCount = 0;

        for (int frameIndex = 0; frameIndex < results.size(); frameIndex++) {
            final PhotonPipelineResult result = results.get(frameIndex);
            final int addedTags = addTagsWithAllCorners(result.getTargets(), tagIDs, tagCornersPixels, tagCount);

            frameTimestampsSeconds[frameIndex] = result.getTimestampSeconds();
            frameSequenceIDs[frameIndex] = result.metadata.getSequenceID();
            frameSecondsSinceTimeSync[frameIndex] = result.metadata.timeSinceLastPong / 1e6;
            tagCountsPerFrame[frameIndex] = addedTags;
            tagCount += addedTags;
        }

        return new FlattenedTagFrames(
                frameTimestampsSeconds,
                frameSequenceIDs,
                frameSecondsSinceTimeSync,
                tagCountsPerFrame,
                Arrays.copyOf(tagIDs, tagCount),
                Arrays.copyOf(tagCornersPixels, tagCount * VALUES_PER_TAG)
        );
    }

    /**
     * Converts the 4 corners of a tag to an array of pixels, in the order PhotonVision reports them.
     * For fiducials, PhotonVision reports the corners counter-clockwise around the tag, starting at the tag's bottom left corner.
     * The pixels are in image space, where the origin is the top left of the image, x goes right and y goes down.
     *
     * @param corners the 4 detected corners of a tag
     * @return the array {x0, y0, x1, y1, x2, y2, x3, y3}
     */
    public static double[] cornersToPixelArray(List<TargetCorner> corners) {
        final double[] pixels = new double[VALUES_PER_TAG];

        for (int i = 0; i < CORNERS_PER_TAG; i++) {
            pixels[i * 2] = corners.get(i).x;
            pixels[i * 2 + 1] = corners.get(i).y;
        }

        return pixels;
    }

    private static int addTagsWithAllCorners(List<PhotonTrackedTarget> targets, int[] tagIDs, double[] tagCornersPixels, int firstTagIndex) {
        int tagIndex = firstTagIndex;

        for (PhotonTrackedTarget target : targets) {
            final List<TargetCorner> corners = target.getDetectedCorners();
            if (corners.size() != CORNERS_PER_TAG)
                continue;

            tagIDs[tagIndex] = target.getFiducialId();
            System.arraycopy(cornersToPixelArray(corners), 0, tagCornersPixels, tagIndex * VALUES_PER_TAG, VALUES_PER_TAG);
            tagIndex++;
        }

        return tagIndex - firstTagIndex;
    }

    public record FlattenedTagFrames(double[] frameTimestampsSeconds, long[] frameSequenceIDs, double[] frameSecondsSinceTimeSync,
                                     int[] tagCountsPerFrame, int[] tagIDs, double[] tagCornersPixels) {
    }
}
