package frc.trigon.robot.poseestimation.apriltagcamera.io.photoncamera;

import org.junit.jupiter.api.Test;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.photonvision.targeting.TargetCorner;

import java.util.List;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;

public class TagFrameFlattenerTest {
    private static final double TOLERANCE = 1e-12;

    @Test
    void cornersAreFlattenedInTheOrderPhotonVisionReportsThem() {
        final List<TargetCorner> corners = createCorners(10);

        assertArrayEquals(new double[]{10, 11, 12, 13, 14, 15, 16, 17}, TagFrameFlattener.cornersToPixelArray(corners), TOLERANCE);
    }

    @Test
    void resultsAreFlattenedWithTheirTagsInOrder() {
        final TagFrameFlattener.FlattenedTagFrames flattenedFrames = TagFrameFlattener.flatten(List.of(
                createResult(1.5, createTag(7, createCorners(1))),
                createResult(1.6),
                createResult(1.7, createTag(3, createCorners(11)), createTag(9, createCorners(21)))
        ));

        assertArrayEquals(new double[]{1.5, 1.7}, flattenedFrames.frameTimestampsSeconds(), TOLERANCE);
        assertArrayEquals(new int[]{1, 2}, flattenedFrames.tagCountsPerFrame());
        assertArrayEquals(new int[]{7, 3, 9}, flattenedFrames.tagIDs());
        assertArrayEquals(new double[]{
                1, 2, 3, 4, 5, 6, 7, 8,
                11, 12, 13, 14, 15, 16, 17, 18,
                21, 22, 23, 24, 25, 26, 27, 28
        }, flattenedFrames.tagCornersPixels(), TOLERANCE);
    }

    @Test
    void tagsWithoutExactlyFourCornersAreLeftOut() {
        final TagFrameFlattener.FlattenedTagFrames flattenedFrames = TagFrameFlattener.flatten(List.of(
                createResult(2.0, createTag(4, createCorners(1).subList(0, 3)), createTag(5, createCorners(31))),
                createResult(2.1, createTag(6, List.of()))
        ));

        assertArrayEquals(new double[]{2.0}, flattenedFrames.frameTimestampsSeconds(), TOLERANCE);
        assertArrayEquals(new int[]{1}, flattenedFrames.tagCountsPerFrame());
        assertArrayEquals(new int[]{5}, flattenedFrames.tagIDs());
        assertArrayEquals(new double[]{31, 32, 33, 34, 35, 36, 37, 38}, flattenedFrames.tagCornersPixels(), TOLERANCE);
    }

    @Test
    void noResultsFlattenToEmptyArrays() {
        final TagFrameFlattener.FlattenedTagFrames flattenedFrames = TagFrameFlattener.flatten(List.of());

        assertArrayEquals(new double[0], flattenedFrames.frameTimestampsSeconds(), TOLERANCE);
        assertArrayEquals(new int[0], flattenedFrames.tagCountsPerFrame());
        assertArrayEquals(new int[0], flattenedFrames.tagIDs());
        assertArrayEquals(new double[0], flattenedFrames.tagCornersPixels(), TOLERANCE);
    }

    private PhotonPipelineResult createResult(double timestampSeconds, PhotonTrackedTarget... targets) {
        final long timestampMicroseconds = Math.round(timestampSeconds * 1e6);
        return new PhotonPipelineResult(0, timestampMicroseconds, timestampMicroseconds, 0, List.of(targets));
    }

    private PhotonTrackedTarget createTag(int tagID, List<TargetCorner> detectedCorners) {
        final PhotonTrackedTarget target = new PhotonTrackedTarget();
        target.fiducialId = tagID;
        target.detectedCorners = detectedCorners;
        return target;
    }

    /**
     * Creates 4 corners whose values count up from the given value, so every value shows where it ended up.
     */
    private List<TargetCorner> createCorners(double firstValue) {
        return List.of(
                new TargetCorner(firstValue, firstValue + 1),
                new TargetCorner(firstValue + 2, firstValue + 3),
                new TargetCorner(firstValue + 4, firstValue + 5),
                new TargetCorner(firstValue + 6, firstValue + 7)
        );
    }
}
