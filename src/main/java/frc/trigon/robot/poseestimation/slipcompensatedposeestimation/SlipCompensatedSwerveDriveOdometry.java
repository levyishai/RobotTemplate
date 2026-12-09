package frc.trigon.robot.poseestimation.slipcompensatedposeestimation;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;

import java.util.function.Supplier;

/**
 * A {@link SwerveDriveOdometry} that compensates for the wheels slipping on the carpet, which the drive encoders can't measure.
 * Each module's measured position is corrected before it's used for the odometry:
 * Traction slip - when a wheel pushes with a high force (for example when accelerating hard or pushing against another robot), it spins faster than the robot moves.
 * The slip speed is proportional to the drive torque current above a threshold, so the slipped distance is removed from the module's distance.
 * Distance scale - under load the wheels slightly over-measure the distance the robot drives, so the distance is scaled down.
 * Since this class is an {@link edu.wpi.first.math.kinematics.Odometry}, it can also be used to construct an {@link edu.wpi.first.math.estimator.PoseEstimator}.
 */
public class SlipCompensatedSwerveDriveOdometry extends SwerveDriveOdometry {
    private final Supplier<double[]> driveTorqueCurrentsAmpsSupplier;
    private final SlipCompensationConfig slipCompensationConfig;
    private final double odometryPeriodSeconds;
    private final double[] accumulatedTractionSlipsMeters;

    /**
     * Constructs a new SlipCompensatedSwerveDriveOdometry.
     *
     * @param kinematics                      the swerve drive kinematics of the robot
     * @param gyroAngle                       the current angle reported by the gyro
     * @param modulePositions                 the current distance and angle of each module
     * @param initialPose                     the starting pose of the robot
     * @param driveTorqueCurrentsAmpsSupplier supplies the current drive torque current of each module, in the same order as the module positions
     * @param slipCompensationConfig          the constants of the slip compensation
     */
    public SlipCompensatedSwerveDriveOdometry(SwerveDriveKinematics kinematics, Rotation2d gyroAngle, SwerveModulePosition[] modulePositions, Pose2d initialPose,
                                              Supplier<double[]> driveTorqueCurrentsAmpsSupplier, SlipCompensationConfig slipCompensationConfig) {
        super(kinematics, gyroAngle, compensateModulePositions(modulePositions, new double[modulePositions.length], slipCompensationConfig.wheelDistanceScale()), initialPose);
        this.driveTorqueCurrentsAmpsSupplier = driveTorqueCurrentsAmpsSupplier;
        this.slipCompensationConfig = slipCompensationConfig;
        this.odometryPeriodSeconds = 1 / slipCompensationConfig.odometryFrequencyHertz();
        this.accumulatedTractionSlipsMeters = new double[modulePositions.length];
    }

    /**
     * Constructs a new SlipCompensatedSwerveDriveOdometry, starting at the origin of the field.
     *
     * @param kinematics                      the swerve drive kinematics of the robot
     * @param gyroAngle                       the current angle reported by the gyro
     * @param modulePositions                 the current distance and angle of each module
     * @param driveTorqueCurrentsAmpsSupplier supplies the current drive torque current of each module, in the same order as the module positions
     * @param slipCompensationConfig          the constants of the slip compensation
     */
    public SlipCompensatedSwerveDriveOdometry(SwerveDriveKinematics kinematics, Rotation2d gyroAngle, SwerveModulePosition[] modulePositions,
                                              Supplier<double[]> driveTorqueCurrentsAmpsSupplier, SlipCompensationConfig slipCompensationConfig) {
        this(kinematics, gyroAngle, modulePositions, new Pose2d(), driveTorqueCurrentsAmpsSupplier, slipCompensationConfig);
    }

    @Override
    public void resetPosition(Rotation2d gyroAngle, SwerveModulePosition[] modulePositions, Pose2d pose) {
        super.resetPosition(gyroAngle, compensateModulePositions(modulePositions, accumulatedTractionSlipsMeters, slipCompensationConfig.wheelDistanceScale()), pose);
    }

    @Override
    public Pose2d update(Rotation2d gyroAngle, SwerveModulePosition[] modulePositions) {
        accumulateTractionSlips();
        return super.update(gyroAngle, compensateModulePositions(modulePositions, accumulatedTractionSlipsMeters, slipCompensationConfig.wheelDistanceScale()));
    }

    /**
     * Corrects the measured module positions for the traction slip and the distance scale.
     *
     * @param modulePositions     the measured distance and angle of each module
     * @param tractionSlipsMeters the accumulated traction slip of each module
     * @param wheelDistanceScale  the scale of the distance the wheels measure
     * @return the corrected module positions
     */
    private static SwerveModulePosition[] compensateModulePositions(SwerveModulePosition[] modulePositions, double[] tractionSlipsMeters, double wheelDistanceScale) {
        final SwerveModulePosition[] compensatedModulePositions = new SwerveModulePosition[modulePositions.length];
        for (int i = 0; i < modulePositions.length; i++) {
            compensatedModulePositions[i] = new SwerveModulePosition(
                    (modulePositions[i].distanceMeters - tractionSlipsMeters[i]) * wheelDistanceScale,
                    modulePositions[i].angle
            );
        }
        return compensatedModulePositions;
    }

    /**
     * Adds the distance each wheel slipped since the last update to its accumulated traction slip.
     * A wheel slips in the direction of its drive torque current, at a speed proportional to the current above the traction threshold.
     */
    private void accumulateTractionSlips() {
        final double[] driveTorqueCurrentsAmps = driveTorqueCurrentsAmpsSupplier.get();

        for (int i = 0; i < accumulatedTractionSlipsMeters.length; i++) {
            final double currentAboveThresholdAmps = Math.max(Math.abs(driveTorqueCurrentsAmps[i]) - slipCompensationConfig.minimumTorqueCurrentForTractionSlipAmps(), 0);
            final double slipSpeedMetersPerSecond = Math.signum(driveTorqueCurrentsAmps[i]) * slipCompensationConfig.tractionSlipGainMetersPerSecondPerAmp() * currentAboveThresholdAmps;
            accumulatedTractionSlipsMeters[i] += slipSpeedMetersPerSecond * odometryPeriodSeconds;
        }
    }
}
