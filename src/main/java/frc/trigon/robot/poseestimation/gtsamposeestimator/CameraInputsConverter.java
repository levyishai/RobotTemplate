package frc.trigon.robot.poseestimation.gtsamposeestimator;

import com.levyishai.gtsamlocalizer.PoseCandidate;
import com.levyishai.gtsamlocalizer.TagFrame;
import com.levyishai.gtsamlocalizer.TagObservation;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import frc.trigon.lib.utilities.DynamicCameraTransform;
import frc.trigon.robot.poseestimation.apriltagcamera.AprilTagCameraIO;
import frc.trigon.robot.poseestimation.apriltagcamera.io.photoncamera.TagFrameFlattener;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;

/**
 * Converts an AprilTag camera's logged inputs into the GTSAM localizer's inputs: its frames, rebuilt from the flat arrays
 * {@link TagFrameFlattener} logs, and the camera's own pose solve as a candidate the localizer may reinitialize from.
 */
public class CameraInputsConverter {
    /**
     * Rebuilds the frames a camera logged this cycle. Tags farther than {@link GTSAMPoseEstimatorConstants#MAXIMUM_TAG_DISTANCE_METERS},
     * by {@link #estimateTagDistanceMeters}, are left out, and so are frames without tags, which carry nothing for the localizer.
     *
     * @param cameraID               the camera's ID in the localizer's config
     * @param inputs                 the camera's logged inputs
     * @param dynamicCameraTransform the camera's transform from the robot's center, which gives a frame its own mount only when the camera
     *                               moves
     * @return the frames, in the order they were captured
     */
    public static List<TagFrame> createTagFrames(int cameraID, AprilTagCameraIO.AprilTagCameraInputs inputs,
                                                 DynamicCameraTransform dynamicCameraTransform) {
        final List<TagFrame> frames = new ArrayList<>();
        final Transform3d staticRobotToCamera = dynamicCameraTransform.get3dRobotCenterToCamera(0);
        int firstTagIndex = 0;

        for (int frameIndex = 0; frameIndex < inputs.tagCountsPerFrame.length; frameIndex++) {
            final int tagCount = inputs.tagCountsPerFrame[frameIndex];
            final List<TagObservation> observations = tagCount > 0 && frameIndex < inputs.frameTimestampsSeconds.length &&
                    hasTags(inputs, firstTagIndex, tagCount) ? createTagObservations(inputs, firstTagIndex, tagCount) : List.of();
            if (!observations.isEmpty()) {
                final double captureTimeSeconds = inputs.frameTimestampsSeconds[frameIndex];
                final Transform3d robotToCamera = dynamicCameraTransform.get3dRobotCenterToCamera(captureTimeSeconds);
                frames.add(new TagFrame(
                        cameraID,
                        captureTimeSeconds,
                        observations,
                        robotToCamera.equals(staticRobotToCamera) ? null : robotToCamera
                ));
            }
            firstTagIndex += tagCount;
        }
        return frames;
    }

    /**
     * Creates a pose candidate from the camera's own solve of its newest frame, which the localizer uses only to reinitialize when it is
     * lost or asked to. The localizer checks a candidate against its frame (the tags' distance and the corners' fit), so a solve whose
     * frame lost tags to the far-tag cutoff gives no candidate: the frame no longer has the tags it was solved with, and the candidate
     * would be trusted unchecked.
     *
     * @param cameraID               the camera's ID in the localizer's config
     * @param inputs                 the camera's logged inputs
     * @param dynamicCameraTransform the camera's transform from the robot's center
     * @return the candidate, or nothing without a solve this cycle or when its frame has a tag past the cutoff
     */
    public static Optional<PoseCandidate> createPoseCandidate(int cameraID, AprilTagCameraIO.AprilTagCameraInputs inputs,
                                                              DynamicCameraTransform dynamicCameraTransform) {
        if (!inputs.hasResult || inputs.bestCameraSolvePNPPose == null || inputs.visibleTagIDs.length == 0)
            return Optional.empty();
        if (hasFarTag(inputs, inputs.latestResultTimestampSeconds))
            return Optional.empty();

        final double timeSeconds = inputs.latestResultTimestampSeconds;
        final Pose3d fieldToRobot = dynamicCameraTransform.calculate3dRobotPose(inputs.bestCameraSolvePNPPose, timeSeconds);
        return Optional.of(new PoseCandidate(cameraID, timeSeconds, fieldToRobot, inputs.poseAmbiguity, calculateSolveTagCount(inputs)));
    }

    /**
     * The camera IO reports an ambiguity of 0 only for a multi-tag solve; otherwise the solve came from its best tag alone, whatever the
     * number of visible tags, and must count as single-tag so the localizer checks its ambiguity.
     */
    private static int calculateSolveTagCount(AprilTagCameraIO.AprilTagCameraInputs inputs) {
        return inputs.poseAmbiguity == 0 ? inputs.visibleTagIDs.length : 1;
    }

    /**
     * @return whether a camera has reported its calibration, which the localizer needs before it can use the camera
     */
    public static boolean hasCalibration(AprilTagCameraIO.AprilTagCameraInputs inputs) {
        return inputs.cameraMatrix.length == 9 && inputs.distortionCoefficients.length == 8;
    }

    /**
     * @return whether the frame captured at the time has a tag the far-tag cutoff leaves out
     */
    private static boolean hasFarTag(AprilTagCameraIO.AprilTagCameraInputs inputs, double captureTimeSeconds) {
        int firstTagIndex = 0;
        for (int frameIndex = 0; frameIndex < inputs.tagCountsPerFrame.length; frameIndex++) {
            final int tagCount = inputs.tagCountsPerFrame[frameIndex];
            if (frameIndex < inputs.frameTimestampsSeconds.length && Math.abs(inputs.frameTimestampsSeconds[frameIndex] - captureTimeSeconds) < 1e-6 &&
                    tagCount > 0 && hasTags(inputs, firstTagIndex, tagCount)) {
                for (int tagIndex = firstTagIndex; tagIndex < firstTagIndex + tagCount; tagIndex++)
                    if (isTooFar(inputs, getCornersPixels(inputs, tagIndex)))
                        return true;
            }
            firstTagIndex += tagCount;
        }
        return false;
    }

    private static boolean isTooFar(AprilTagCameraIO.AprilTagCameraInputs inputs, double[] cornersPixels) {
        return inputs.cameraMatrix.length == 9 &&
                estimateTagDistanceMeters(cornersPixels, inputs.cameraMatrix) > GTSAMPoseEstimatorConstants.MAXIMUM_TAG_DISTANCE_METERS;
    }

    private static double[] getCornersPixels(AprilTagCameraIO.AprilTagCameraInputs inputs, int tagIndex) {
        final int firstValueIndex = tagIndex * TagFrameFlattener.VALUES_PER_TAG;
        return Arrays.copyOfRange(inputs.frameTagCornersPixels, firstValueIndex, firstValueIndex + TagFrameFlattener.VALUES_PER_TAG);
    }

    private static boolean hasTags(AprilTagCameraIO.AprilTagCameraInputs inputs, int firstTagIndex, int tagCount) {
        final int endTagIndex = firstTagIndex + tagCount;
        return endTagIndex <= inputs.frameTagIDs.length && endTagIndex * TagFrameFlattener.VALUES_PER_TAG <= inputs.frameTagCornersPixels.length;
    }

    private static List<TagObservation> createTagObservations(AprilTagCameraIO.AprilTagCameraInputs inputs, int firstTagIndex, int tagCount) {
        final List<TagObservation> observations = new ArrayList<>(tagCount);
        for (int tagIndex = firstTagIndex; tagIndex < firstTagIndex + tagCount; tagIndex++) {
            final double[] cornersPixels = getCornersPixels(inputs, tagIndex);
            if (!isTooFar(inputs, cornersPixels))
                observations.add(new TagObservation(inputs.frameTagIDs[tagIndex], cornersPixels));
        }
        return observations;
    }

    /**
     * Estimates a tag's distance from the camera by its size as the camera sees it: the angle between the rays to two neighboring corners,
     * for the edge that spans the widest angle (the one a turned tag shortens least), is the tag's size over its distance. Angles, unlike
     * pixels, do not grow toward the edge of the image: a wide camera's pixels would show a tag there at about 0.7 of its distance. The lens
     * distortion is not undone, which is plenty for leaving far tags out.
     *
     * @param cornersPixels the tag's 4 corners, {x0, y0, x1, y1, x2, y2, x3, y3}, in pixels
     * @param cameraMatrix  the camera's matrix, row by row: {fx, 0, cx, 0, fy, cy, 0, 0, 1}
     * @return the distance, in meters
     */
    static double estimateTagDistanceMeters(double[] cornersPixels, double[] cameraMatrix) {
        double widestEdgeRadians = 0;
        for (int corner = 0; corner < 4; corner++) {
            final double[] ray = getRay(cornersPixels, corner, cameraMatrix), nextRay = getRay(cornersPixels, (corner + 1) % 4, cameraMatrix);
            final double cosine = ray[0] * nextRay[0] + ray[1] * nextRay[1] + ray[2] * nextRay[2];
            widestEdgeRadians = Math.max(widestEdgeRadians, Math.acos(Math.max(-1, Math.min(1, cosine))));
        }
        return GTSAMPoseEstimatorConstants.TAG_SIZE_METERS / (2 * Math.tan(widestEdgeRadians / 2));
    }

    /**
     * @return the unit ray from the camera through a corner, in the camera's optical frame
     */
    private static double[] getRay(double[] cornersPixels, int corner, double[] cameraMatrix) {
        final double x = (cornersPixels[corner * 2] - cameraMatrix[2]) / cameraMatrix[0];
        final double y = (cornersPixels[corner * 2 + 1] - cameraMatrix[5]) / cameraMatrix[4];
        final double length = Math.sqrt(x * x + y * y + 1);
        return new double[]{x / length, y / length, 1 / length};
    }
}
