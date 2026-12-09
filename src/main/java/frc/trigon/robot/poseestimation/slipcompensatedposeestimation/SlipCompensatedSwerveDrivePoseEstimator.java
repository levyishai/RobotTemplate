package frc.trigon.robot.poseestimation.slipcompensatedposeestimation;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.PoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.TimeInterpolatableBuffer;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;

import java.util.function.Supplier;

/**
 * A swerve drive pose estimator that fuses {@link SlipCompensatedSwerveDriveOdometry} with vision measurements.
 * Unlike WPILib's {@link edu.wpi.first.math.estimator.SwerveDrivePoseEstimator}, which always trusts the odometry the same,
 * it tracks how uncertain the odometry's position has become since the last vision measurement, which grows with every meter the robot drives.
 * Each vision measurement is trusted according to the uncertainty the odometry gained until the moment the measurement was taken.
 * This keeps the pose as smooth as WPILib's while the robot barely moves, and lets vision correct it quickly after the robot drove without seeing tags.
 * It's used exactly like WPILib's {@link edu.wpi.first.math.estimator.SwerveDrivePoseEstimator}, but also requires the drive torque currents of the modules.
 */
public class SlipCompensatedSwerveDrivePoseEstimator extends PoseEstimator<SwerveModulePosition[]> {
    /**
     * The history length of WPILib's pose estimator. Vision measurements older than this are ignored.
     */
    private static final double ODOMETRY_UNCERTAINTY_HISTORY_SECONDS = 1.5;

    private final SlipCompensatedSwerveDriveOdometry odometry;
    private final OdometryUncertaintyConfig odometryUncertaintyConfig;
    private final double minimumOdometryStandardDeviationMeters;
    private final TimeInterpolatableBuffer<Double> odometryUncertaintyGrowthBuffer = TimeInterpolatableBuffer.createDoubleBuffer(ODOMETRY_UNCERTAINTY_HISTORY_SECONDS);
    private double totalOdometryUncertaintyGrowthMeters = 0;
    private double odometryUncertaintyGrowthAtLastVisionMeasurementMeters = 0;
    private double odometryStandardDeviationMeters;
    private double latestOdometryTimestampSeconds = Double.NEGATIVE_INFINITY;
    private double lastVisionMeasurementTimestampSeconds = Double.NEGATIVE_INFINITY;

    /**
     * Constructs a new SlipCompensatedSwerveDrivePoseEstimator.
     *
     * @param kinematics                          the swerve drive kinematics of the robot
     * @param gyroAngle                           the current angle reported by the gyro
     * @param modulePositions                     the current distance and angle of each module
     * @param initialPose                         the starting pose of the robot
     * @param stateStandardDeviations             the standard deviations of the odometry's pose estimate (x and y in meters, and heading in radians).
     *                                            The translation standard deviation is the odometry's uncertainty right after a vision measurement or a reset,
     *                                            and it grows from there as the robot drives
     * @param visionMeasurementStandardDeviations the standard deviations of the vision measurements (x and y in meters, and heading in radians)
     * @param driveTorqueCurrentsAmpsSupplier     supplies the current drive torque current of each module, in the same order as the module positions
     * @param slipCompensationConfig              the constants of the odometry's slip compensation
     * @param odometryUncertaintyConfig           the constants of how the odometry's uncertainty grows
     */
    public SlipCompensatedSwerveDrivePoseEstimator(SwerveDriveKinematics kinematics, Rotation2d gyroAngle, SwerveModulePosition[] modulePositions, Pose2d initialPose,
                                                   Matrix<N3, N1> stateStandardDeviations, Matrix<N3, N1> visionMeasurementStandardDeviations,
                                                   Supplier<double[]> driveTorqueCurrentsAmpsSupplier,
                                                   SlipCompensationConfig slipCompensationConfig, OdometryUncertaintyConfig odometryUncertaintyConfig) {
        this(
                kinematics,
                new SlipCompensatedSwerveDriveOdometry(kinematics, gyroAngle, modulePositions, initialPose, driveTorqueCurrentsAmpsSupplier, slipCompensationConfig),
                stateStandardDeviations,
                visionMeasurementStandardDeviations,
                odometryUncertaintyConfig
        );
    }

    private SlipCompensatedSwerveDrivePoseEstimator(SwerveDriveKinematics kinematics, SlipCompensatedSwerveDriveOdometry odometry,
                                                    Matrix<N3, N1> stateStandardDeviations, Matrix<N3, N1> visionMeasurementStandardDeviations,
                                                    OdometryUncertaintyConfig odometryUncertaintyConfig) {
        super(kinematics, odometry, stateStandardDeviations, visionMeasurementStandardDeviations);
        this.odometry = odometry;
        this.odometryUncertaintyConfig = odometryUncertaintyConfig;
        this.minimumOdometryStandardDeviationMeters = stateStandardDeviations.get(0, 0);
        this.odometryStandardDeviationMeters = minimumOdometryStandardDeviationMeters;
    }

    @Override
    public Pose2d updateWithTime(double currentTimeSeconds, Rotation2d gyroAngle, SwerveModulePosition[] wheelPositions) {
        final Translation2d previousOdometryTranslation = odometry.getPoseMeters().getTranslation();
        final Pose2d estimatedPose = super.updateWithTime(currentTimeSeconds, gyroAngle, wheelPositions);

        final double drivenDistanceMeters = odometry.getPoseMeters().getTranslation().getDistance(previousOdometryTranslation);
        totalOdometryUncertaintyGrowthMeters += odometryUncertaintyConfig.standardDeviationGrowthPerMeter() * drivenDistanceMeters;
        odometryUncertaintyGrowthBuffer.addSample(currentTimeSeconds, totalOdometryUncertaintyGrowthMeters);
        latestOdometryTimestampSeconds = currentTimeSeconds;
        return estimatedPose;
    }

    /**
     * Adds a vision measurement, trusting it more the more uncertain the odometry became until the moment it was taken.
     * Only the translation standard deviations are adjusted, the heading is fused like in WPILib's pose estimator.
     * A measurement without a finite translation standard deviation carries no position information,
     * so it's fused like in WPILib's pose estimator and doesn't affect the odometry's uncertainty.
     * If the odometry's minimum translation standard deviation isn't positive, all measurements are fused like in WPILib's pose estimator.
     *
     * @param visionRobotPoseMeters    the pose of the robot measured by vision
     * @param timestampSeconds         the timestamp of the vision measurement
     * @param visionMeasurementStdDevs the standard deviations of the vision measurement (x and y in meters, and heading in radians)
     */
    @Override
    public void addVisionMeasurement(Pose2d visionRobotPoseMeters, double timestampSeconds, Matrix<N3, N1> visionMeasurementStdDevs) {
        if (latestOdometryTimestampSeconds - ODOMETRY_UNCERTAINTY_HISTORY_SECONDS > timestampSeconds)
            return;

        final double visionStandardDeviationMeters = visionMeasurementStdDevs.get(0, 0);
        if (!Double.isFinite(visionStandardDeviationMeters) || minimumOdometryStandardDeviationMeters <= 0) {
            super.addVisionMeasurement(visionRobotPoseMeters, timestampSeconds, visionMeasurementStdDevs);
            return;
        }

        growOdometryUncertaintyUntil(timestampSeconds);
        final double visionTrustFactor = minimumOdometryStandardDeviationMeters / odometryStandardDeviationMeters;
        super.addVisionMeasurement(visionRobotPoseMeters, timestampSeconds, scaleTranslationStandardDeviations(visionMeasurementStdDevs, visionTrustFactor));
        shrinkOdometryUncertaintyAfterVisionMeasurement(visionStandardDeviationMeters);
    }

    @Override
    public void resetPosition(Rotation2d gyroAngle, SwerveModulePosition[] wheelPositions, Pose2d poseMeters) {
        super.resetPosition(gyroAngle, wheelPositions, poseMeters);
        resetOdometryUncertainty();
    }

    @Override
    public void resetPose(Pose2d pose) {
        super.resetPose(pose);
        resetOdometryUncertainty();
    }

    @Override
    public void resetTranslation(Translation2d translation) {
        super.resetTranslation(translation);
        resetOdometryUncertainty();
    }

    /**
     * Adds the uncertainty the odometry gained between the last vision measurement and the given timestamp.
     * The uncertainty only grows if enough time passed without vision measurements, and then all of it is added at once.
     * This way, while vision measurements keep arriving, the pose estimator behaves exactly like WPILib's.
     * A measurement older than the last one adds no uncertainty.
     *
     * @param timestampSeconds the timestamp of the vision measurement
     */
    private void growOdometryUncertaintyUntil(double timestampSeconds) {
        final double uncertaintyGrowthAtMeasurementMeters = odometryUncertaintyGrowthBuffer.getSample(timestampSeconds).orElse(totalOdometryUncertaintyGrowthMeters);
        if (timestampSeconds - lastVisionMeasurementTimestampSeconds >= odometryUncertaintyConfig.minimumSecondsWithoutVisionForGrowth())
            odometryStandardDeviationMeters += Math.max(uncertaintyGrowthAtMeasurementMeters - odometryUncertaintyGrowthAtLastVisionMeasurementMeters, 0);
        odometryUncertaintyGrowthAtLastVisionMeasurementMeters = Math.max(odometryUncertaintyGrowthAtLastVisionMeasurementMeters, uncertaintyGrowthAtMeasurementMeters);
        lastVisionMeasurementTimestampSeconds = Math.max(lastVisionMeasurementTimestampSeconds, timestampSeconds);
    }

    /**
     * Combines the odometry's uncertainty with the vision measurement's, the same way WPILib's pose estimator weighs them.
     *
     * @param visionStandardDeviationMeters the translation standard deviation of the fused vision measurement
     */
    private void shrinkOdometryUncertaintyAfterVisionMeasurement(double visionStandardDeviationMeters) {
        final double combinedStandardDeviationMeters = odometryStandardDeviationMeters * visionStandardDeviationMeters / (odometryStandardDeviationMeters + visionStandardDeviationMeters);
        odometryStandardDeviationMeters = Math.max(combinedStandardDeviationMeters, minimumOdometryStandardDeviationMeters);
    }

    private void resetOdometryUncertainty() {
        odometryStandardDeviationMeters = minimumOdometryStandardDeviationMeters;
        odometryUncertaintyGrowthAtLastVisionMeasurementMeters = totalOdometryUncertaintyGrowthMeters;
    }

    private Matrix<N3, N1> scaleTranslationStandardDeviations(Matrix<N3, N1> standardDeviations, double factor) {
        return VecBuilder.fill(standardDeviations.get(0, 0) * factor, standardDeviations.get(1, 0) * factor, standardDeviations.get(2, 0));
    }
}
