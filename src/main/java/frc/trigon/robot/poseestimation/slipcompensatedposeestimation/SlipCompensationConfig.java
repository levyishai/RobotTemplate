package frc.trigon.robot.poseestimation.slipcompensatedposeestimation;

/**
 * The constants of {@link SlipCompensatedSwerveDriveOdometry}, calibrated from match logs by comparing the odometry to the estimated robot pose.
 * A wheel distance scale of 1 and a traction slip gain of 0 make the odometry behave exactly like WPILib's.
 */
public record SlipCompensationConfig(double wheelDistanceScale,
                                     double tractionSlipGainMetersPerSecondPerAmp,
                                     double minimumTorqueCurrentForTractionSlipAmps,
                                     double odometryFrequencyHertz) {
    /**
     * Constructs a new SlipCompensationConfig.
     *
     * @param wheelDistanceScale                      the scale of the distance the wheels measure. Under load the wheels slightly over-measure the distance the robot drives
     * @param tractionSlipGainMetersPerSecondPerAmp   how fast a wheel slips for every amp of drive torque current above the minimum
     * @param minimumTorqueCurrentForTractionSlipAmps the drive torque current above which the wheels start slipping
     * @param odometryFrequencyHertz                  the frequency the odometry is updated at
     */
    public SlipCompensationConfig {
    }
}
