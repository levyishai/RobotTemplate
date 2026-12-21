package frc.trigon.robot.poseestimation.gtsamposeestimator;

import com.levyishai.gtsamlocalizer.OdometryStep;
import com.levyishai.gtsamlocalizer.PoseStandardDeviations;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;

import java.util.ArrayList;
import java.util.List;

/**
 * Turns consecutive swerve odometry samples into odometry steps for the GTSAM localizer, each with an uncertainty that grows when the
 * wheels are probably wrong:
 * <ul>
 *     <li>the kinematic residual: what is left after fitting the chassis motion to the four module displacements by least squares;</li>
 *     <li>the wheel versus gyro yaw mismatch: the yaw change the modules imply minus the gyro's, over the same step;</li>
 *     <li>a collision or airtime: the gyro's horizontal acceleration spikes, or its pitch or roll pass a bound. The uncertainty is then
 *     multiplied for the step and a short time after it.</li>
 * </ul>
 * The step's rotation comes from the gyro, like WPILib's swerve odometry. A step whose wheel and gyro yaw changes disagree wildly (the gyro
 * was set, for example) is dropped, and the localizer bridges the gap.
 */
public class OdometryStepBuilder {
    private final SwerveDriveKinematics kinematics;
    private final Translation2d[] moduleLocations;
    private SwerveModulePosition[] previousWheelPositions = null;
    private Rotation2d previousGyroRotation = null;
    private double previousTimestampSeconds = 0;
    private double collisionEndTimestampSeconds = Double.NEGATIVE_INFINITY;
    private double latestKinematicResidualMeters = 0, latestYawMismatchRadians = 0;
    private boolean wasCollisionDetected = false;
    private int droppedStepCount = 0;

    /**
     * @param moduleLocations the swerve modules' locations relative to the robot's center, in the order of the wheel positions
     */
    public OdometryStepBuilder(Translation2d[] moduleLocations) {
        this.moduleLocations = moduleLocations;
        this.kinematics = new SwerveDriveKinematics(moduleLocations);
    }

    /**
     * Builds the steps between consecutive samples, including the step from the previous call's last sample. All arrays hold one value
     * per sample, in time order.
     *
     * @param wheelPositions             the module positions of each sample
     * @param gyroRotations              the gyro's yaw at each sample
     * @param timestampsSeconds          the time of each sample, on the robot clock
     * @param pitchDegrees               the gyro's pitch at each sample, or an empty array when unknown
     * @param rollDegrees                the gyro's roll at each sample, or an empty array when unknown
     * @param horizontalAccelerationsG   the gyro's horizontal acceleration magnitude at each sample, in g, or an empty array when unknown
     * @return the steps, in time order
     */
    public List<OdometryStep> addSamples(SwerveModulePosition[][] wheelPositions, Rotation2d[] gyroRotations, double[] timestampsSeconds,
                                         double[] pitchDegrees, double[] rollDegrees, double[] horizontalAccelerationsG) {
        final List<OdometryStep> steps = new ArrayList<>();
        final int sampleCount = Math.min(wheelPositions.length, Math.min(gyroRotations.length, timestampsSeconds.length));
        wasCollisionDetected = false;
        for (int i = 0; i < sampleCount; i++) {
            if (isCollision(i, pitchDegrees, rollDegrees, horizontalAccelerationsG))
                collisionEndTimestampSeconds = timestampsSeconds[i] + GTSAMPoseEstimatorConstants.COLLISION_HOLD_SECONDS;
            if (previousWheelPositions != null) {
                final OdometryStep step = createStep(wheelPositions[i], gyroRotations[i], timestampsSeconds[i]);
                if (step != null)
                    steps.add(step);
            }
            previousWheelPositions = wheelPositions[i];
            previousGyroRotation = gyroRotations[i];
            previousTimestampSeconds = timestampsSeconds[i];
        }
        return steps;
    }

    /**
     * Forgets the previous sample, so no step spans a pose reset (which also sets the gyro).
     */
    public void reset() {
        previousWheelPositions = null;
        previousGyroRotation = null;
    }

    public double getLatestKinematicResidualMeters() {
        return latestKinematicResidualMeters;
    }

    public double getLatestYawMismatchRadians() {
        return latestYawMismatchRadians;
    }

    /**
     * @return whether a collision was detected, or was still being held, during the last call's samples
     */
    public boolean wasCollisionDetected() {
        return wasCollisionDetected;
    }

    /**
     * @return how many steps were dropped since this builder was created, for a time that did not move forward or a yaw mismatch past
     * the limit
     */
    public int getDroppedStepCount() {
        return droppedStepCount;
    }

    private OdometryStep createStep(SwerveModulePosition[] wheelPositions, Rotation2d gyroRotation, double timestampSeconds) {
        if (!(timestampSeconds > previousTimestampSeconds)) {
            droppedStepCount++;
            return null;
        }

        final Twist2d wheelTwist = kinematics.toTwist2d(previousWheelPositions, wheelPositions);
        final double gyroYawChangeRadians = MathUtil.angleModulus(gyroRotation.minus(previousGyroRotation).getRadians());
        final double yawMismatchRadians = Math.abs(MathUtil.angleModulus(wheelTwist.dtheta - gyroYawChangeRadians));
        latestKinematicResidualMeters = calculateKinematicResidualMeters(wheelTwist, wheelPositions);
        latestYawMismatchRadians = yawMismatchRadians;
        if (yawMismatchRadians > GTSAMPoseEstimatorConstants.MAXIMUM_ODOMETRY_YAW_MISMATCH_RADIANS) {
            droppedStepCount++;
            return null;
        }

        final Twist2d twist = new Twist2d(wheelTwist.dx, wheelTwist.dy, gyroYawChangeRadians);
        final Pose2d endPose = Pose2d.kZero.exp(twist);
        final Transform3d motion = new Transform3d(Pose3d.kZero, new Pose3d(endPose));
        final boolean isCollision = timestampSeconds <= collisionEndTimestampSeconds;
        wasCollisionDetected |= isCollision;
        return new OdometryStep(
                previousTimestampSeconds,
                timestampSeconds,
                motion,
                calculateStandardDeviations(endPose.getTranslation().getNorm(), Math.abs(gyroYawChangeRadians), latestKinematicResidualMeters,
                        yawMismatchRadians, isCollision)
        );
    }

    /**
     * Compares each module's measured displacement with the one the fitted chassis motion predicts for it.
     */
    private double calculateKinematicResidualMeters(Twist2d wheelTwist, SwerveModulePosition[] wheelPositions) {
        double squaredResidualSum = 0;
        for (int i = 0; i < moduleLocations.length; i++) {
            final double distanceMeters = wheelPositions[i].distanceMeters - previousWheelPositions[i].distanceMeters;
            final Rotation2d angle = wheelPositions[i].angle;
            final double predictedXMeters = wheelTwist.dx - wheelTwist.dtheta * moduleLocations[i].getY();
            final double predictedYMeters = wheelTwist.dy + wheelTwist.dtheta * moduleLocations[i].getX();
            final double errorXMeters = distanceMeters * angle.getCos() - predictedXMeters;
            final double errorYMeters = distanceMeters * angle.getSin() - predictedYMeters;
            squaredResidualSum += errorXMeters * errorXMeters + errorYMeters * errorYMeters;
        }
        return Math.sqrt(squaredResidualSum);
    }

    private PoseStandardDeviations calculateStandardDeviations(double stepLengthMeters, double stepRotationRadians, double kinematicResidualMeters,
                                                               double yawMismatchRadians, boolean isCollision) {
        final double factor = isCollision ? GTSAMPoseEstimatorConstants.COLLISION_STANDARD_DEVIATION_FACTOR : 1;
        final double translationStandardDeviationMeters = factor * (
                GTSAMPoseEstimatorConstants.ODOMETRY_TRANSLATION_STANDARD_DEVIATION_FLOOR_METERS +
                        GTSAMPoseEstimatorConstants.ODOMETRY_TRANSLATION_STANDARD_DEVIATION_PER_METER * stepLengthMeters +
                        GTSAMPoseEstimatorConstants.ODOMETRY_KINEMATIC_RESIDUAL_GAIN * kinematicResidualMeters +
                        GTSAMPoseEstimatorConstants.ODOMETRY_YAW_MISMATCH_GAIN_METERS_PER_RADIAN * yawMismatchRadians
        );
        final double rotationStandardDeviationRadians = factor * (
                GTSAMPoseEstimatorConstants.ODOMETRY_ROTATION_STANDARD_DEVIATION_FLOOR_RADIANS +
                        GTSAMPoseEstimatorConstants.ODOMETRY_ROTATION_STANDARD_DEVIATION_PER_RADIAN * stepRotationRadians
        );
        return new PoseStandardDeviations(
                translationStandardDeviationMeters,
                translationStandardDeviationMeters,
                translationStandardDeviationMeters,
                rotationStandardDeviationRadians,
                rotationStandardDeviationRadians,
                rotationStandardDeviationRadians
        );
    }

    private boolean isCollision(int sampleIndex, double[] pitchDegrees, double[] rollDegrees, double[] horizontalAccelerationsG) {
        return isAbove(pitchDegrees, sampleIndex, GTSAMPoseEstimatorConstants.COLLISION_TILT_THRESHOLD_DEGREES) ||
                isAbove(rollDegrees, sampleIndex, GTSAMPoseEstimatorConstants.COLLISION_TILT_THRESHOLD_DEGREES) ||
                isAbove(horizontalAccelerationsG, sampleIndex, GTSAMPoseEstimatorConstants.COLLISION_HORIZONTAL_ACCELERATION_THRESHOLD_G);
    }

    private boolean isAbove(double[] values, int index, double threshold) {
        return index < values.length && Math.abs(values[index]) > threshold;
    }
}
