package frc.trigon.robot.poseestimation.robotposeestimator;

public class RobotPoseEstimatorConstants {
    /**
     * How often the swerve's devices send the signals the odometry uses. The odometry itself runs once per robot loop with the newest ones, without the signal thread,
     * since the test robot's swerve is on the roboRIO's CAN bus, where Phoenix can't wait for multiple signals.
     */
    public static final double ODOMETRY_FREQUENCY_HERTZ = 100;
    /**
     * Whether the GTSAM localizer runs next to the existing estimator. When false, the robot behaves exactly as without it.
     */
    public static final boolean GTSAM_LOCALIZER_ENABLED = true;

    static final StandardDeviations ODOMETRY_STANDARD_DEVIATIONS = new StandardDeviations(0.003, 0.0002);
    static final double
            MAXIMUM_TRANSLATION_VELOCITY_FOR_RELATIVE_ROBOT_POSE_SOURCE_OFFSET_RESETTING_METERS_PER_SECOND = 0,
            MAXIMUM_THETA_VELOCITY_FOR_RELATIVE_ROBOT_POSE_SOURCE_OFFSET_RESETTING_RADIANS_PER_SECOND = 0;
}