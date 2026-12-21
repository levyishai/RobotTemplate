package frc.trigon.robot.poseestimation.gtsamposeestimator;

import com.levyishai.gtsamlocalizer.OdometryStep;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

class OdometryStepBuilderTest {
    private static final Translation2d[] MODULE_LOCATIONS = {
            new Translation2d(0.3, 0.3),
            new Translation2d(0.3, -0.3),
            new Translation2d(-0.3, 0.3),
            new Translation2d(-0.3, -0.3)
    };
    private static final double[] NO_SIGNAL = new double[0];
    private static final double STRAIGHT_STEP_METERS = 0.02;
    private static final double STRAIGHT_STEP_STANDARD_DEVIATION_METERS =
            GTSAMPoseEstimatorConstants.ODOMETRY_TRANSLATION_STANDARD_DEVIATION_FLOOR_METERS +
                    GTSAMPoseEstimatorConstants.ODOMETRY_TRANSLATION_STANDARD_DEVIATION_PER_METER * STRAIGHT_STEP_METERS;

    private static SwerveModulePosition[] createModulePositions(double[] distancesMeters, Rotation2d[] angles) {
        final SwerveModulePosition[] positions = new SwerveModulePosition[distancesMeters.length];
        for (int i = 0; i < positions.length; i++)
            positions[i] = new SwerveModulePosition(distancesMeters[i], angles[i]);
        return positions;
    }

    private static SwerveModulePosition[] createStraightPositions(double distanceMeters) {
        return createModulePositions(
                new double[]{distanceMeters, distanceMeters, distanceMeters, distanceMeters},
                new Rotation2d[]{Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero}
        );
    }

    private static List<OdometryStep> addStraightSamples(OdometryStepBuilder builder, int sampleCount, double[] horizontalAccelerationsG) {
        final SwerveModulePosition[][] positions = new SwerveModulePosition[sampleCount][];
        final Rotation2d[] gyroRotations = new Rotation2d[sampleCount];
        final double[] timestamps = new double[sampleCount];
        for (int i = 0; i < sampleCount; i++) {
            positions[i] = createStraightPositions(i * STRAIGHT_STEP_METERS);
            gyroRotations[i] = Rotation2d.kZero;
            timestamps[i] = i * 0.02;
        }
        return builder.addSamples(positions, gyroRotations, timestamps, NO_SIGNAL, NO_SIGNAL, horizontalAccelerationsG);
    }

    @Test
    void straightDriveHasOnlyTheFloorAndThePercentage() {
        final List<OdometryStep> steps = addStraightSamples(new OdometryStepBuilder(MODULE_LOCATIONS), 2, NO_SIGNAL);

        assertEquals(1, steps.size());
        final OdometryStep step = steps.get(0);
        assertEquals(0, step.startTimeSeconds(), 1e-12);
        assertEquals(0.02, step.endTimeSeconds(), 1e-12);
        assertEquals(STRAIGHT_STEP_METERS, step.motion().getX(), 1e-12);
        assertEquals(0, step.motion().getY(), 1e-12);
        assertEquals(STRAIGHT_STEP_STANDARD_DEVIATION_METERS, step.standardDeviations().x(), 1e-12);
        assertEquals(STRAIGHT_STEP_STANDARD_DEVIATION_METERS, step.standardDeviations().y(), 1e-12);
    }

    @Test
    void rotationInPlaceHasNoResidualAndTurnsWithTheGyro() {
        final double yawChangeRadians = 0.04;
        final SwerveModulePosition[] start = new SwerveModulePosition[4];
        final SwerveModulePosition[] end = new SwerveModulePosition[4];
        for (int i = 0; i < 4; i++) {
            final Rotation2d angle = new Rotation2d(Math.atan2(MODULE_LOCATIONS[i].getX(), -MODULE_LOCATIONS[i].getY()));
            start[i] = new SwerveModulePosition(0, angle);
            end[i] = new SwerveModulePosition(yawChangeRadians * MODULE_LOCATIONS[i].getNorm(), angle);
        }
        final OdometryStepBuilder builder = new OdometryStepBuilder(MODULE_LOCATIONS);

        final List<OdometryStep> steps = builder.addSamples(new SwerveModulePosition[][]{start, end},
                new Rotation2d[]{Rotation2d.kZero, new Rotation2d(yawChangeRadians)}, new double[]{0, 0.02}, NO_SIGNAL, NO_SIGNAL, NO_SIGNAL);

        assertEquals(1, steps.size());
        assertEquals(0, builder.getLatestKinematicResidualMeters(), 1e-9);
        assertEquals(0, builder.getLatestYawMismatchRadians(), 1e-9);
        assertEquals(yawChangeRadians, steps.get(0).motion().getRotation().getZ(), 1e-9);
        assertEquals(0, steps.get(0).motion().getTranslation().getNorm(), 1e-9);
    }

    @Test
    void slippingModuleRaisesTheUncertainty() {
        final OdometryStepBuilder builder = new OdometryStepBuilder(MODULE_LOCATIONS);
        final SwerveModulePosition[] end = createModulePositions(
                new double[]{0.03, STRAIGHT_STEP_METERS, STRAIGHT_STEP_METERS, STRAIGHT_STEP_METERS},
                new Rotation2d[]{Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero}
        );

        final List<OdometryStep> steps = builder.addSamples(new SwerveModulePosition[][]{createStraightPositions(0), end},
                new Rotation2d[]{Rotation2d.kZero, Rotation2d.kZero}, new double[]{0, 0.02}, NO_SIGNAL, NO_SIGNAL, NO_SIGNAL);

        assertTrue(builder.getLatestKinematicResidualMeters() > 0.004, "residual " + builder.getLatestKinematicResidualMeters());
        assertTrue(steps.get(0).standardDeviations().x() > STRAIGHT_STEP_STANDARD_DEVIATION_METERS + 0.004);
    }

    @Test
    void wheelVersusGyroYawMismatchRaisesTheUncertainty() {
        final OdometryStepBuilder builder = new OdometryStepBuilder(MODULE_LOCATIONS);
        final double gyroYawChangeRadians = 0.05;

        final List<OdometryStep> steps = builder.addSamples(
                new SwerveModulePosition[][]{createStraightPositions(0), createStraightPositions(STRAIGHT_STEP_METERS)},
                new Rotation2d[]{Rotation2d.kZero, new Rotation2d(gyroYawChangeRadians)}, new double[]{0, 0.02}, NO_SIGNAL, NO_SIGNAL, NO_SIGNAL);

        assertEquals(gyroYawChangeRadians, builder.getLatestYawMismatchRadians(), 1e-9);
        assertEquals(gyroYawChangeRadians, steps.get(0).motion().getRotation().getZ(), 1e-9);
        assertEquals(STRAIGHT_STEP_STANDARD_DEVIATION_METERS +
                        GTSAMPoseEstimatorConstants.ODOMETRY_YAW_MISMATCH_GAIN_METERS_PER_RADIAN * gyroYawChangeRadians,
                steps.get(0).standardDeviations().x(), 1e-6, "the turning step's chord is slightly shorter than the wheels' 2 cm");
    }

    @Test
    void gyroJumpDropsTheStep() {
        final OdometryStepBuilder builder = new OdometryStepBuilder(MODULE_LOCATIONS);

        final List<OdometryStep> steps = builder.addSamples(
                new SwerveModulePosition[][]{createStraightPositions(0), createStraightPositions(STRAIGHT_STEP_METERS)},
                new Rotation2d[]{Rotation2d.kZero, Rotation2d.fromDegrees(90)}, new double[]{0, 0.02}, NO_SIGNAL, NO_SIGNAL, NO_SIGNAL);

        assertTrue(steps.isEmpty());
        assertEquals(1, builder.getDroppedStepCount());
    }

    @Test
    void timeThatDoesNotMoveForwardDropsTheStep() {
        final OdometryStepBuilder builder = new OdometryStepBuilder(MODULE_LOCATIONS);

        final List<OdometryStep> steps = builder.addSamples(
                new SwerveModulePosition[][]{createStraightPositions(0), createStraightPositions(STRAIGHT_STEP_METERS)},
                new Rotation2d[]{Rotation2d.kZero, Rotation2d.kZero}, new double[]{0.02, 0.02}, NO_SIGNAL, NO_SIGNAL, NO_SIGNAL);

        assertTrue(steps.isEmpty());
        assertEquals(1, builder.getDroppedStepCount());
    }

    /**
     * The collision factor covers the step with the spike and the hold time after it, then the uncertainty returns to normal.
     */
    @Test
    void accelerationSpikeMultipliesTheUncertaintyForTheHoldTime() {
        final int sampleCount = 40;
        final double[] horizontalAccelerationsG = new double[sampleCount];
        horizontalAccelerationsG[5] = GTSAMPoseEstimatorConstants.COLLISION_HORIZONTAL_ACCELERATION_THRESHOLD_G + 1;
        final OdometryStepBuilder builder = new OdometryStepBuilder(MODULE_LOCATIONS);

        final List<OdometryStep> steps = addStraightSamples(builder, sampleCount, horizontalAccelerationsG);

        final double collisionStandardDeviation = STRAIGHT_STEP_STANDARD_DEVIATION_METERS * GTSAMPoseEstimatorConstants.COLLISION_STANDARD_DEVIATION_FACTOR;
        final int holdSamples = (int) Math.round(GTSAMPoseEstimatorConstants.COLLISION_HOLD_SECONDS / 0.02);
        assertEquals(STRAIGHT_STEP_STANDARD_DEVIATION_METERS, steps.get(3).standardDeviations().x(), 1e-12);
        assertEquals(collisionStandardDeviation, steps.get(4).standardDeviations().x(), 1e-12);
        assertEquals(collisionStandardDeviation, steps.get(4 + holdSamples - 1).standardDeviations().x(), 1e-12);
        assertEquals(STRAIGHT_STEP_STANDARD_DEVIATION_METERS, steps.get(4 + holdSamples + 1).standardDeviations().x(), 1e-12);
        assertTrue(builder.wasCollisionDetected());
    }

    @Test
    void tiltCountsAsACollision() {
        final OdometryStepBuilder builder = new OdometryStepBuilder(MODULE_LOCATIONS);
        final double tiltedDegrees = GTSAMPoseEstimatorConstants.COLLISION_TILT_THRESHOLD_DEGREES + 1;

        final List<OdometryStep> steps = builder.addSamples(
                new SwerveModulePosition[][]{createStraightPositions(0), createStraightPositions(STRAIGHT_STEP_METERS)},
                new Rotation2d[]{Rotation2d.kZero, Rotation2d.kZero}, new double[]{0, 0.02}, new double[]{0, 0}, new double[]{0, tiltedDegrees},
                NO_SIGNAL);

        assertEquals(STRAIGHT_STEP_STANDARD_DEVIATION_METERS * GTSAMPoseEstimatorConstants.COLLISION_STANDARD_DEVIATION_FACTOR,
                steps.get(0).standardDeviations().x(), 1e-12);
    }

    @Test
    void stepsContinueAcrossCallsUntilAReset() {
        final OdometryStepBuilder builder = new OdometryStepBuilder(MODULE_LOCATIONS);
        final SwerveModulePosition[][] firstSample = {createStraightPositions(0)};
        final SwerveModulePosition[][] secondSample = {createStraightPositions(STRAIGHT_STEP_METERS)};

        assertTrue(builder.addSamples(firstSample, new Rotation2d[]{Rotation2d.kZero}, new double[]{0}, NO_SIGNAL, NO_SIGNAL, NO_SIGNAL).isEmpty());
        assertEquals(1, builder.addSamples(secondSample, new Rotation2d[]{Rotation2d.kZero}, new double[]{0.02}, NO_SIGNAL, NO_SIGNAL, NO_SIGNAL).size());

        builder.reset();
        assertTrue(builder.addSamples(firstSample, new Rotation2d[]{Rotation2d.kZero}, new double[]{0.04}, NO_SIGNAL, NO_SIGNAL, NO_SIGNAL).isEmpty());
    }
}
