package frc.trigon.robot.poseestimation.slipcompensatedposeestimation;

/**
 * The constants of how {@link SlipCompensatedSwerveDrivePoseEstimator} tracks the odometry's uncertainty.
 * The more the robot drove since the last vision measurement, the more the next vision measurement is trusted.
 * A standard deviation growth of 0 makes the pose estimator behave exactly like WPILib's.
 */
public record OdometryUncertaintyConfig(double standardDeviationGrowthPerMeter,
                                        double minimumSecondsWithoutVisionForGrowth) {
    /**
     * Constructs a new OdometryUncertaintyConfig.
     *
     * @param standardDeviationGrowthPerMeter      how much the odometry's position standard deviation grows for every meter the robot drives
     * @param minimumSecondsWithoutVisionForGrowth the time without vision measurements after which the growth counts, and then all of it is added at once.
     *                                             While vision measurements keep arriving more often than this, the pose estimator behaves exactly like WPILib's
     */
    public OdometryUncertaintyConfig {
    }
}
