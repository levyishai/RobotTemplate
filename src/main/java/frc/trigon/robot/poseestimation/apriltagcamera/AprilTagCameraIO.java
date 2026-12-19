package frc.trigon.robot.poseestimation.apriltagcamera;

import edu.wpi.first.math.geometry.Pose3d;
import frc.trigon.lib.hardware.RobotHardwareStats;
import frc.trigon.lib.utilities.DynamicCameraTransform;
import org.littletonrobotics.junction.AutoLog;

public class AprilTagCameraIO {
    static AprilTagCameraIO generateIO(AprilTagCameraConstants.AprilTagCameraType aprilTagCameraType, String name, DynamicCameraTransform dynamicCameraTransform) {
        if (RobotHardwareStats.isReplay())
            return new AprilTagCameraIO();
        if (RobotHardwareStats.isSimulation())
            aprilTagCameraType = AprilTagCameraConstants.AprilTagCameraType.SIMULATION_CAMERA;

        return aprilTagCameraType.createIOFunction.apply(name, dynamicCameraTransform);
    }

    protected void updateInputs(AprilTagCameraInputsAutoLogged inputs) {
    }

    @AutoLog
    public static class AprilTagCameraInputs {
        public boolean hasResult = false;
        public boolean hasConstrainedResult = false;
        public double latestResultTimestampSeconds = 0;
        public Pose3d bestCameraSolvePNPPose = new Pose3d();
        public Pose3d alternateCameraSolvePNPPose = new Pose3d();
        public Pose3d constrainedSolvePNPPose = new Pose3d();
        public int[] visibleTagIDs = new int[0];
        public double poseAmbiguity = 1;
        public double[] distancesFromTags = new double[0];

        /**
         * The capture timestamp of every frame received since the last loop, including frames with no tags, in the robot's clock.
         */
        public double[] frameTimestampsSeconds = new double[0];
        /**
         * The camera's frame number of each frame. It counts up by 1 per frame the camera processed, so a gap means frames were dropped.
         */
        public long[] frameSequenceIDs = new long[0];
        /**
         * How long before each frame the camera last synced its clock with the robot. A large value means the frame's timestamp may be wrong.
         */
        public double[] frameSecondsSinceTimeSync = new double[0];
        /**
         * The number of tags in each frame. The tags of all frames are stored one after the other in {@link #frameTagIDs} and {@link #frameTagCornersPixels}.
         */
        public int[] tagCountsPerFrame = new int[0];
        public int[] frameTagIDs = new int[0];
        /**
         * The 4 detected corners of each tag, as 8 values per tag: {x0, y0, x1, y1, x2, y2, x3, y3}, in pixels, before undistorting.
         * The corners go counter-clockwise around the tag, starting at its bottom left corner.
         * The image origin is the top left, x goes right and y goes down.
         */
        public double[] frameTagCornersPixels = new double[0];
        /**
         * The camera matrix in row-major order {fx, 0, cx, 0, fy, cy, 0, 0, 1}, in pixels, or empty if the camera did not publish its calibration.
         */
        public double[] cameraMatrix = new double[0];
        /**
         * The 8 distortion coefficients in OpenCV's order {k1, k2, p1, p2, k3, k4, k5, k6}, or empty if the camera did not publish its calibration.
         */
        public double[] distortionCoefficients = new double[0];
    }
}