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

    @Test
    void calibrationNeedsTheMatrixAndTheEightCoefficients() {
        final AprilTagCameraIO.AprilTagCameraInputs inputs = new AprilTagCameraIO.AprilTagCameraInputs();
        assertFalse(CameraInputsConverter.hasCalibration(inputs));

        inputs.cameraMatrix = new double[9];
        inputs.distortionCoefficients = new double[8];
        assertTrue(CameraInputsConverter.hasCalibration(inputs));
    }
}
