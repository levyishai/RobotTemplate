package frc.trigon.robot.poseestimation.robotposeestimator;

import frc.trigon.robot.poseestimation.slipcompensatedposeestimation.OdometryUncertaintyConfig;
import frc.trigon.robot.poseestimation.slipcompensatedposeestimation.SlipCompensationConfig;

public class RobotPoseEstimatorConstants {
    public static final double ODOMETRY_FREQUENCY_HERTZ = 250;

    static final StandardDeviations ODOMETRY_STANDARD_DEVIATIONS = new StandardDeviations(0.003, 0.0002);
    static final double
            MAXIMUM_TRANSLATION_VELOCITY_FOR_RELATIVE_ROBOT_POSE_SOURCE_OFFSET_RESETTING_METERS_PER_SECOND = 0,
            MAXIMUM_THETA_VELOCITY_FOR_RELATIVE_ROBOT_POSE_SOURCE_OFFSET_RESETTING_RADIANS_PER_SECOND = 0;

    static final SlipCompensationConfig SLIP_COMPENSATION_CONFIG = new SlipCompensationConfig(
            0.975,
            0.004,
            40,
            ODOMETRY_FREQUENCY_HERTZ
    );
    static final OdometryUncertaintyConfig ODOMETRY_UNCERTAINTY_CONFIG = new OdometryUncertaintyConfig(
            0.003,
            0.2
    );
}