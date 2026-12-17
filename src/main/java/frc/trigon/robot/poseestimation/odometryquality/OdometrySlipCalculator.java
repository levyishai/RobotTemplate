package frc.trigon.robot.poseestimation.odometryquality;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import org.littletonrobotics.junction.Logger;

import java.util.Arrays;

/**
 * Calculates and logs signals that show how much the swerve odometry can be trusted on each odometry step.
 * When the wheels slip, skid or lose contact with the ground, the wheel measurements stop describing the robot's real motion, and these signals grow.
 * The signals are calculated only from the logged odometry, so they can be calculated again in replay.
 */
public class OdometrySlipCalculator {
    private final SwerveDriveKinematics kinematics;
    private final Translation2d[] moduleLocations;
    private SwerveModulePosition[] previousPositions = null;
    private Rotation2d previousGyroRotation = null;
    private boolean shouldSkipNextOdometryUpdates = false;

    public OdometrySlipCalculator(SwerveDriveKinematics kinematics) {
        this.kinematics = kinematics;
        this.moduleLocations = kinematics.getModules();
    }

    /**
     * Calculates and logs the slip signals of every step between the given odometry updates, and the step from the last update of the previous call.
     *
     * @param swerveWheelPositions the swerve wheel positions of each odometry update since the last call
     * @param gyroRotations        the gyro rotations of each odometry update since the last call
     */
    public void logSlipSignals(SwerveModulePosition[][] swerveWheelPositions, Rotation2d[] gyroRotations) {
        final OdometrySlipSignals[] stepsSignals = calculateStepsSignals(swerveWheelPositions, gyroRotations);

        Logger.recordOutput("OdometrySlip/KinematicResidualsMeters", Arrays.stream(stepsSignals).mapToDouble(OdometrySlipSignals::kinematicResidualMeters).toArray());
        Logger.recordOutput("OdometrySlip/WheelMinusGyroYawsRadians", Arrays.stream(stepsSignals).mapToDouble(OdometrySlipSignals::wheelMinusGyroYawRadians).toArray());
        Logger.recordOutput("OdometrySlip/StepLengthsMeters", Arrays.stream(stepsSignals).mapToDouble(OdometrySlipSignals::stepLengthMeters).toArray());
    }

    /**
     * Restarts the steps after the gyro's yaw was set, so the jump in yaw is not counted as slip.
     * Setting the yaw waits until the gyro applies it, while the odometry thread keeps sampling.
     * Because of that, only the odometry updates of the next call can contain both the old and the new yaw, so they are skipped, and the steps restart from the call after it.
     */
    public void resetAfterGyroYawChange() {
        shouldSkipNextOdometryUpdates = true;
    }

    /**
     * Calculates the slip signals of every step between the given odometry updates, and the step from the last update of the previous call.
     * The very first update only sets the starting point, because a step needs a start and an end.
     *
     * @param swerveWheelPositions the swerve wheel positions of each odometry update since the last call
     * @param gyroRotations        the gyro rotations of each odometry update since the last call
     * @return the slip signals of each step, in order
     */
    OdometrySlipSignals[] calculateStepsSignals(SwerveModulePosition[][] swerveWheelPositions, Rotation2d[] gyroRotations) {
        if (shouldSkipNextOdometryUpdates) {
            shouldSkipNextOdometryUpdates = false;
            previousPositions = null;
            previousGyroRotation = null;
            return new OdometrySlipSignals[0];
        }

        final OdometrySlipSignals[] stepsSignals = new OdometrySlipSignals[swerveWheelPositions.length];
        int totalSteps = 0;

        for (int i = 0; i < swerveWheelPositions.length; i++) {
            if (previousPositions != null) {
                stepsSignals[totalSteps] = calculate(previousPositions, swerveWheelPositions[i], previousGyroRotation, gyroRotations[i]);
                totalSteps++;
            }

            previousPositions = swerveWheelPositions[i];
            previousGyroRotation = gyroRotations[i];
        }

        return Arrays.copyOf(stepsSignals, totalSteps);
    }

    /**
     * Calculates the slip signals of one odometry step.
     * <p>
     * The kinematic residual shows how well one robot motion explains the movement of all 4 modules.
     * The modules' movements are fitted to a single robot motion (dx, dy, dtheta) with least squares, and the residual is the size of what is left over.
     * A robot that is rigid and has all of its wheels on the ground leaves almost nothing, so a large residual means at least one wheel is wrong.
     * <p>
     * The wheel versus gyro yaw is the robot's yaw change according to the wheels, minus the yaw change according to the gyro.
     * It grows when the robot skids sideways or spins on the spot, because the wheels do not show the real rotation.
     *
     * @param previousPositions    the module positions at the start of the step
     * @param currentPositions     the module positions at the end of the step
     * @param previousGyroRotation the gyro's rotation at the start of the step
     * @param currentGyroRotation  the gyro's rotation at the end of the step
     * @return the slip signals of the step
     */
    OdometrySlipSignals calculate(SwerveModulePosition[] previousPositions, SwerveModulePosition[] currentPositions, Rotation2d previousGyroRotation, Rotation2d currentGyroRotation) {
        final Twist2d wheelsTwist = kinematics.toTwist2d(previousPositions, currentPositions);
        final double gyroYawChangeRadians = currentGyroRotation.minus(previousGyroRotation).getRadians();

        return new OdometrySlipSignals(
                calculateKinematicResidualMeters(previousPositions, currentPositions, wheelsTwist),
                wheelsTwist.dtheta - gyroYawChangeRadians,
                Math.hypot(wheelsTwist.dx, wheelsTwist.dy)
        );
    }

    private double calculateKinematicResidualMeters(SwerveModulePosition[] previousPositions, SwerveModulePosition[] currentPositions, Twist2d fittedTwist) {
        double squaredResidualMeters = 0;

        for (int i = 0; i < moduleLocations.length; i++) {
            final double distanceChangeMeters = currentPositions[i].distanceMeters - previousPositions[i].distanceMeters;
            final Translation2d measuredModuleMovement = new Translation2d(distanceChangeMeters, currentPositions[i].angle);
            final Translation2d predictedModuleMovement = new Translation2d(
                    fittedTwist.dx - fittedTwist.dtheta * moduleLocations[i].getY(),
                    fittedTwist.dy + fittedTwist.dtheta * moduleLocations[i].getX()
            );
            squaredResidualMeters += measuredModuleMovement.minus(predictedModuleMovement).getSquaredNorm();
        }

        return Math.sqrt(squaredResidualMeters);
    }

    /**
     * @param kinematicResidualMeters  the size of the module movement that no single robot motion explains
     * @param wheelMinusGyroYawRadians the yaw change according to the wheels, minus the yaw change according to the gyro
     * @param stepLengthMeters         the distance the robot moved in the step, according to the wheels
     */
    public record OdometrySlipSignals(double kinematicResidualMeters, double wheelMinusGyroYawRadians,
                                      double stepLengthMeters) {
    }
}
