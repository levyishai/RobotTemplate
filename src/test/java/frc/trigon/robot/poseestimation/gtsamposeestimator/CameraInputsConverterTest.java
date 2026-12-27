package frc.trigon.robot.poseestimation.gtsamposeestimator;

import com.levyishai.gtsamlocalizer.PoseCandidate;
import com.levyishai.gtsamlocalizer.TagFrame;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import frc.trigon.lib.utilities.DynamicCameraTransform;
import frc.trigon.robot.poseestimation.apriltagcamera.AprilTagCameraIO;
import frc.trigon.robot.poseestimation.apriltagcamera.io.photoncamera.TagFrameFlattener;
import org.junit.jupiter.api.Test;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.photonvision.targeting.TargetCorner;

import java.util.List;
import java.util.Optional;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

class CameraInputsConverterTest {
    private static final double TOLERANCE = 1e-12;
    private static final Transform3d ROBOT_TO_CAMERA = new Transform3d(0.2, -0.1, 0.5, new Rotation3d(0, -0.3, 0.1));
    private static final DynamicCameraTransform STATIC_TRANSFORM = new DynamicCameraTransform(ROBOT_TO_CAMERA);
    private static final double FOCAL_LENGTH_PIXELS = 900;
    private static final double[] CAMERA_MATRIX = {FOCAL_LENGTH_PIXELS, 0, 800, 0, FOCAL_LENGTH_PIXELS, 600, 0, 0, 1};

    private static AprilTagCameraIO.AprilTagCameraInputs createInputs(List<PhotonPipelineResult> results) {
        final TagFrameFlattener.FlattenedTagFrames flattenedFrames = TagFrameFlattener.flatten(results);
        final AprilTagCameraIO.AprilTagCameraInputs inputs = new AprilTagCameraIO.AprilTagCameraInputs();
        inputs.frameTimestampsSeconds = flattenedFrames.frameTimestampsSeconds();
        inputs.tagCountsPerFrame = flattenedFrames.tagCountsPerFrame();
        inputs.frameTagIDs = flattenedFrames.tagIDs();
        inputs.frameTagCornersPixels = flattenedFrames.tagCornersPixels();
        return inputs;
    }

    private static PhotonPipelineResult createResult(double timestampSeconds, PhotonTrackedTarget... targets) {
        final long timestampMicroseconds = Math.round(timestampSeconds * 1e6);
        return new PhotonPipelineResult(0, timestampMicroseconds, timestampMicroseconds, 0, List.of(targets));
    }

    private static PhotonTrackedTarget createTag(int tagID, double firstCornerValue) {
        final PhotonTrackedTarget target = new PhotonTrackedTarget();
        target.fiducialId = tagID;
        target.detectedCorners = List.of(
                new TargetCorner(firstCornerValue, firstCornerValue + 1),
                new TargetCorner(firstCornerValue + 2, firstCornerValue + 3),
                new TargetCorner(firstCornerValue + 4, firstCornerValue + 5),
                new TargetCorner(firstCornerValue + 6, firstCornerValue + 7)
        );
        return target;
    }

    /**
     * @return the corners of a square of the given edge, counter-clockwise from the bottom left, with its horizontal edges scaled as for a
     * tag turned away from the camera
     */
    private static double[] createSquareCorners(double edgePixels, double horizontalScale) {
        final double halfWidthPixels = edgePixels * horizontalScale / 2, halfHeightPixels = edgePixels / 2;
        return new double[]{
                800 - halfWidthPixels, 600 + halfHeightPixels,
                800 + halfWidthPixels, 600 + halfHeightPixels,
                800 + halfWidthPixels, 600 - halfHeightPixels,
                800 - halfWidthPixels, 600 - halfHeightPixels
        };
    }

    private static PhotonTrackedTarget createSquareTag(int tagID, double distanceMeters) {
        final double[] corners = createSquareCorners(FOCAL_LENGTH_PIXELS * GTSAMPoseEstimatorConstants.TAG_SIZE_METERS / distanceMeters, 1);
        final PhotonTrackedTarget target = new PhotonTrackedTarget();
        target.fiducialId = tagID;
        target.detectedCorners = List.of(
                new TargetCorner(corners[0], corners[1]),
                new TargetCorner(corners[2], corners[3]),
                new TargetCorner(corners[4], corners[5]),
                new TargetCorner(corners[6], corners[7])
        );
        return target;
    }

    /**
     * Flattening and rebuilding gives back every frame with tags, with its time and its tags' IDs and corners in PhotonVision's order.
     */
    @Test
    void framesSurviveTheRoundTripThroughTheLoggedArrays() {
        final AprilTagCameraIO.AprilTagCameraInputs inputs = createInputs(List.of(
                createResult(1.5, createTag(7, 1)),
                createResult(1.6),
                createResult(1.7, createTag(3, 11), createTag(9, 21))
        ));

        final List<TagFrame> frames = CameraInputsConverter.createTagFrames(2, inputs, STATIC_TRANSFORM);

        assertEquals(2, frames.size());
        assertEquals(2, frames.get(0).cameraID());
        assertEquals(1.5, frames.get(0).captureTimeSeconds(), TOLERANCE);
        assertEquals(7, frames.get(0).tags().get(0).tagID());
        assertArrayEquals(new double[]{1, 2, 3, 4, 5, 6, 7, 8}, frames.get(0).tags().get(0).cornersPixels(), TOLERANCE);
        assertEquals(1.7, frames.get(1).captureTimeSeconds(), TOLERANCE);
        assertEquals(3, frames.get(1).tags().get(0).tagID());
        assertEquals(9, frames.get(1).tags().get(1).tagID());
        assertArrayEquals(new double[]{21, 22, 23, 24, 25, 26, 27, 28}, frames.get(1).tags().get(1).cornersPixels(), TOLERANCE);
        assertNull(frames.get(0).robotToCamera(), "a static camera uses its configured mount");
    }

    @Test
    void movingCameraGivesEachFrameItsOwnMount() {
        final DynamicCameraTransform turretTransform = new DynamicCameraTransform(timestamp ->
                new Transform3d(0.2, 0, 0.5, new Rotation3d(0, 0, timestamp)));
        final AprilTagCameraIO.AprilTagCameraInputs inputs = createInputs(List.of(createResult(0.4, createTag(5, 1))));

        final List<TagFrame> frames = CameraInputsConverter.createTagFrames(0, inputs, turretTransform);

        assertEquals(0.4, frames.get(0).robotToCamera().getRotation().getZ(), 1e-9);
    }

    @Test
    void truncatedArraysGiveNoFramesInsteadOfAnException() {
        final AprilTagCameraIO.AprilTagCameraInputs inputs = createInputs(List.of(createResult(1.5, createTag(7, 1))));
        inputs.frameTagCornersPixels = new double[4];

        assertTrue(CameraInputsConverter.createTagFrames(0, inputs, STATIC_TRANSFORM).isEmpty());
    }

    @Test
    void cameraSolveBecomesAPoseCandidateAtTheRobotCenter() {
        final AprilTagCameraIO.AprilTagCameraInputs inputs = new AprilTagCameraIO.AprilTagCameraInputs();
        final Pose3d fieldToRobot = new Pose3d(3, 2, 0, new Rotation3d(0, 0, 0.5));
        inputs.hasResult = true;
        inputs.bestCameraSolvePNPPose = fieldToRobot.transformBy(ROBOT_TO_CAMERA);
        inputs.latestResultTimestampSeconds = 2.25;
        inputs.poseAmbiguity = 0;
        inputs.visibleTagIDs = new int[]{4, 5};

        final Optional<PoseCandidate> candidate = CameraInputsConverter.createPoseCandidate(1, inputs, STATIC_TRANSFORM);

        assertTrue(candidate.isPresent());
        assertEquals(1, candidate.get().cameraID());
        assertEquals(2.25, candidate.get().timeSeconds(), TOLERANCE);
        assertEquals(2, candidate.get().tagCount());
        assertEquals(0, candidate.get().fieldToRobot().getTranslation().getDistance(fieldToRobot.getTranslation()), 1e-9);
        assertEquals(0.5, candidate.get().fieldToRobot().getRotation().getZ(), 1e-9);
    }

    /**
     * Without a multi-tag solve the camera's pose comes from its best tag alone, so the candidate counts one tag, and the localizer then
     * checks its ambiguity, however many tags were visible.
     */
    @Test
    void singleTagSolveCountsOneTagEvenWithMoreVisible() {
        final AprilTagCameraIO.AprilTagCameraInputs inputs = new AprilTagCameraIO.AprilTagCameraInputs();
        inputs.hasResult = true;
        inputs.bestCameraSolvePNPPose = new Pose3d();
        inputs.poseAmbiguity = 0.2;
        inputs.visibleTagIDs = new int[]{4, 5, 6};

        assertEquals(1, CameraInputsConverter.createPoseCandidate(0, inputs, STATIC_TRANSFORM).orElseThrow().tagCount());
    }

    @Test
    void noSolveGivesNoCandidate() {
        assertFalse(CameraInputsConverter.createPoseCandidate(0, new AprilTagCameraIO.AprilTagCameraInputs(), STATIC_TRANSFORM).isPresent());
    }

    /**
     * A tag facing the camera at a distance d has edges of f * size / d pixels. Turned away by 60 degrees, its horizontal edges halve, and
     * the vertical ones, the longest, still give the distance.
     */
    @Test
    void tagDistanceComesFromItsLongestEdgeInTheImage() {
        final double distanceMeters = 3;
        final double edgePixels = FOCAL_LENGTH_PIXELS * GTSAMPoseEstimatorConstants.TAG_SIZE_METERS / distanceMeters;

        assertEquals(distanceMeters, CameraInputsConverter.estimateTagDistanceMeters(createSquareCorners(edgePixels, 1), CAMERA_MATRIX), 0.005);
        assertEquals(distanceMeters, CameraInputsConverter.estimateTagDistanceMeters(createSquareCorners(edgePixels, 0.5), CAMERA_MATRIX), 0.005);
    }

    /**
     * A tag 45 degrees off the camera's axis, at the edge of a wide camera's image, is as big in pixels as one on the axis at its depth,
     * which is 0.71 of its distance; the angle it spans gives its distance (to 1%: its nearer edge, which spans the widest angle, is a
     * little closer).
     */
    @Test
    void aTagOffTheCamerasAxisIsFartherThanItsDepth() {
        final double depthMeters = 5;
        final double halfEdgePixels = FOCAL_LENGTH_PIXELS * GTSAMPoseEstimatorConstants.TAG_SIZE_METERS / depthMeters / 2;
        final double centerXPixels = 800 + FOCAL_LENGTH_PIXELS;
        final double[] corners = {
                centerXPixels - halfEdgePixels, 600 + halfEdgePixels,
                centerXPixels + halfEdgePixels, 600 + halfEdgePixels,
                centerXPixels + halfEdgePixels, 600 - halfEdgePixels,
                centerXPixels - halfEdgePixels, 600 - halfEdgePixels
        };

        assertEquals(depthMeters * Math.sqrt(2), CameraInputsConverter.estimateTagDistanceMeters(corners, CAMERA_MATRIX), 0.08);
    }

    /**
     * Tags past the maximum distance are left out of their frame, and a frame left with no tags is left out too.
     */
    @Test
    void farTagsAndFramesWithOnlyFarTagsAreLeftOut() {
        final PhotonTrackedTarget nearTag = createSquareTag(4, 3), farTag = createSquareTag(5, GTSAMPoseEstimatorConstants.MAXIMUM_TAG_DISTANCE_METERS + 1);
        final AprilTagCameraIO.AprilTagCameraInputs inputs = createInputs(List.of(createResult(1.5, nearTag, farTag), createResult(1.6, farTag)));
        inputs.cameraMatrix = CAMERA_MATRIX;
        inputs.distortionCoefficients = new double[8];

        final List<TagFrame> frames = CameraInputsConverter.createTagFrames(0, inputs, STATIC_TRANSFORM);

        assertEquals(1, frames.size());
        assertEquals(1, frames.get(0).tags().size());
        assertEquals(4, frames.get(0).tags().get(0).tagID());
    }

    /**
     * A solve whose frame lost a tag to the cutoff gives no candidate: the localizer checks a candidate against its frame, which no longer
     * has the tag, so it would trust it unchecked. A solve of near tags alone still gives one.
     */
    @Test
    void aSolveWhoseFrameLostAFarTagGivesNoCandidate() {
        final PhotonTrackedTarget nearTag = createSquareTag(4, 3), farTag = createSquareTag(5, GTSAMPoseEstimatorConstants.MAXIMUM_TAG_DISTANCE_METERS + 1);
        final AprilTagCameraIO.AprilTagCameraInputs withFarTag = createInputs(List.of(createResult(1.5, nearTag), createResult(1.6, nearTag, farTag)));
        final AprilTagCameraIO.AprilTagCameraInputs nearOnly = createInputs(List.of(createResult(1.5, nearTag, farTag), createResult(1.6, nearTag)));
        for (final AprilTagCameraIO.AprilTagCameraInputs inputs : List.of(withFarTag, nearOnly)) {
            inputs.cameraMatrix = CAMERA_MATRIX;
            inputs.distortionCoefficients = new double[8];
            inputs.hasResult = true;
            inputs.bestCameraSolvePNPPose = new Pose3d();
            inputs.latestResultTimestampSeconds = 1.6;
            inputs.poseAmbiguity = 0;
            inputs.visibleTagIDs = new int[]{4, 5};
        }

        assertFalse(CameraInputsConverter.createPoseCandidate(0, withFarTag, STATIC_TRANSFORM).isPresent());
        assertTrue(CameraInputsConverter.createPoseCandidate(0, nearOnly, STATIC_TRANSFORM).isPresent());
    }

    /**
     * The far-tag check reads the newest frame's tags from the end of the logged arrays. Arrays cut short, as in a corrupted log, skip the
     * check instead of throwing an exception.
     */
    @Test
    void truncatedArraysSkipTheFarTagCheckInsteadOfAnException() {
        final PhotonTrackedTarget farTag = createSquareTag(5, GTSAMPoseEstimatorConstants.MAXIMUM_TAG_DISTANCE_METERS + 1);
        final AprilTagCameraIO.AprilTagCameraInputs missingTagIDs = createInputs(List.of(createResult(1.6, farTag, farTag)));
        final AprilTagCameraIO.AprilTagCameraInputs missingCorners = createInputs(List.of(createResult(1.6, farTag, farTag)));
        missingTagIDs.frameTagIDs = new int[1];
        missingCorners.frameTagCornersPixels = new double[4];
        for (final AprilTagCameraIO.AprilTagCameraInputs inputs : List.of(missingTagIDs, missingCorners)) {
            inputs.cameraMatrix = CAMERA_MATRIX;
            inputs.distortionCoefficients = new double[8];
            inputs.hasResult = true;
            inputs.bestCameraSolvePNPPose = new Pose3d();
            inputs.latestResultTimestampSeconds = 1.6;
            inputs.poseAmbiguity = 0;
            inputs.visibleTagIDs = new int[]{5, 5};
        }

        assertTrue(CameraInputsConverter.createPoseCandidate(0, missingTagIDs, STATIC_TRANSFORM).isPresent());
        assertTrue(CameraInputsConverter.createPoseCandidate(0, missingCorners, STATIC_TRANSFORM).isPresent());
    }

    @Test
    void calibrationNeedsTheMatrixAndTheEightCoefficients() {
        final AprilTagCameraIO.AprilTagCameraInputs inputs = new AprilTagCameraIO.AprilTagCameraInputs();
        assertFalse(CameraInputsConverter.hasCalibration(inputs));

        inputs.cameraMatrix = new double[9];
        inputs.distortionCoefficients = new double[8];
        assertTrue(CameraInputsConverter.hasCalibration(inputs));
    }
}
