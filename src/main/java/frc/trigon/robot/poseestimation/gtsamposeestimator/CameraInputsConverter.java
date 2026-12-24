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
     * lost or asked to.
     *
     * @param cameraID               the camera's ID in the localizer's config
     * @param inputs                 the camera's logged inputs
     * @param dynamicCameraTransform the camera's transform from the robot's center
     * @return the candidate, or nothing without a solve this cycle
     */
    public static Optional<PoseCandidate> createPoseCandidate(int cameraID, AprilTagCameraIO.AprilTagCameraInputs inputs,
                                                              DynamicCameraTransform dynamicCameraTransform) {
        if (!inputs.hasResult || inputs.bestCameraSolvePNPPose == null || inputs.visibleTagIDs.length == 0)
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

    private static boolean hasTags(AprilTagCameraIO.AprilTagCameraInputs inputs, int firstTagIndex, int tagCount) {
        final int endTagIndex = firstTagIndex + tagCount;
        return endTagIndex <= inputs.frameTagIDs.length && endTagIndex * TagFrameFlattener.VALUES_PER_TAG <= inputs.frameTagCornersPixels.length;
    }

    private static List<TagObservation> createTagObservations(AprilTagCameraIO.AprilTagCameraInputs inputs, int firstTagIndex, int tagCount) {
        final double focalLengthPixels = getFocalLengthPixels(inputs);
        final List<TagObservation> observations = new ArrayList<>(tagCount);
        for (int tagIndex = firstTagIndex; tagIndex < firstTagIndex + tagCount; tagIndex++) {
            final int firstValueIndex = tagIndex * TagFrameFlattener.VALUES_PER_TAG;
            final double[] cornersPixels = Arrays.copyOfRange(inputs.frameTagCornersPixels, firstValueIndex,
                    firstValueIndex + TagFrameFlattener.VALUES_PER_TAG);
            if (estimateTagDistanceMeters(cornersPixels, focalLengthPixels) > GTSAMPoseEstimatorConstants.MAXIMUM_TAG_DISTANCE_METERS)
                continue;
            observations.add(new TagObservation(inputs.frameTagIDs[tagIndex], cornersPixels));
        }
        return observations;
    }

    /**
     * Estimates a tag's distance from the camera by its size in the image: the focal length times the tag's size over its longest edge
     * in pixels. The longest edge is the one a turned tag shortens least, so the estimate holds at any viewing angle to within the lens'
     * distortion and the perspective of a close tag, which is plenty for leaving far tags out.
     *
     * @param cornersPixels     the tag's 4 corners, {x0, y0, x1, y1, x2, y2, x3, y3}, in pixels
     * @param focalLengthPixels the camera's focal length, in pixels
     * @return the distance, in meters
     */
    static double estimateTagDistanceMeters(double[] cornersPixels, double focalLengthPixels) {
        double longestEdgePixels = 0;
        for (int corner = 0; corner < 4; corner++) {
            final int nextCorner = (corner + 1) % 4;
            longestEdgePixels = Math.max(longestEdgePixels, Math.hypot(
                    cornersPixels[nextCorner * 2] - cornersPixels[corner * 2],
                    cornersPixels[nextCorner * 2 + 1] - cornersPixels[corner * 2 + 1]
            ));
        }
        return focalLengthPixels * GTSAMPoseEstimatorConstants.TAG_SIZE_METERS / longestEdgePixels;
    }

    /**
     * @return the mean of the camera's two focal lengths, in pixels, or NaN without a calibration
     */
    private static double getFocalLengthPixels(AprilTagCameraIO.AprilTagCameraInputs inputs) {
        return inputs.cameraMatrix.length == 9 ? (inputs.cameraMatrix[0] + inputs.cameraMatrix[4]) / 2 : Double.NaN;
    }
}
