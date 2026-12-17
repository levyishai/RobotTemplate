package frc.trigon.robot.poseestimation.odometryquality;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

public class OdometrySlipCalculatorTest {
    private static final double TOLERANCE = 1e-9;
    private static final Translation2d[] MODULE_LOCATIONS = {
            new Translation2d(0.3, 0.25),
            new Translation2d(0.3, -0.25),
            new Translation2d(-0.3, 0.25),
            new Translation2d(-0.3, -0.25)
    };
    private final OdometrySlipCalculator slipCalculator = new OdometrySlipCalculator(new SwerveDriveKinematics(MODULE_LOCATIONS));

    @Test
    void straightDrivingWithoutSlipHasNoResidualAndNoYawMismatch() {
        final OdometrySlipCalculator.OdometrySlipSignals signals = calculateForMotion(0.1, 0, 0, 0);

        assertEquals(0, signals.kinematicResidualMeters(), TOLERANCE);
        assertEquals(0, signals.wheelMinusGyroYawRadians(), TOLERANCE);
        assertEquals(0.1, signals.stepLengthMeters(), TOLERANCE);
    }

    @Test
    void drivingWhileRotatingWithoutSlipHasNoResidualWhenTheGyroAgrees() {
        final OdometrySlipCalculator.OdometrySlipSignals signals = calculateForMotion(0.05, 0.02, 0.01, 0.01);

        assertEquals(0, signals.kinematicResidualMeters(), 1e-4);
        assertEquals(0, signals.wheelMinusGyroYawRadians(), 1e-4);
    }

    @Test
    void oneSlippingWheelCreatesAResidual() {
        final SwerveModulePosition[] previousPositions = createModulePositions(0, 0, 0);
        final SwerveModulePosition[] currentPositions = createModulePositions(0.1, 0, 0);
        currentPositions[0] = new SwerveModulePosition(currentPositions[0].distanceMeters + 0.05, currentPositions[0].angle);

        final OdometrySlipCalculator.OdometrySlipSignals signals = slipCalculator.calculate(previousPositions, currentPositions, Rotation2d.kZero, Rotation2d.kZero);

        assertTrue(signals.kinematicResidualMeters() > 0.02, "Residual was " + signals.kinematicResidualMeters());
        assertTrue(signals.kinematicResidualMeters() < 0.05, "Residual was " + signals.kinematicResidualMeters());
    }

    @Test
    void wheelsRotatingMoreThanTheGyroGivesAPositiveYawMismatch() {
        final OdometrySlipCalculator.OdometrySlipSignals signals = calculateForMotion(0, 0, 0.1, 0.06);

        assertEquals(0.04, signals.wheelMinusGyroYawRadians(), 1e-3);
    }

    @Test
    void wheelsRotatingLessThanTheGyroGivesANegativeYawMismatch() {
        final OdometrySlipCalculator.OdometrySlipSignals signals = calculateForMotion(0, 0, 0.1, 0.14);

        assertEquals(-0.04, signals.wheelMinusGyroYawRadians(), 1e-3);
    }

    @Test
    void stepsContinueFromTheLastUpdateOfThePreviousCall() {
        final OdometrySlipCalculator.OdometrySlipSignals[] firstCallSignals = slipCalculator.calculateStepsSignals(
                new SwerveModulePosition[][]{createModulePositions(0, 0, 0), createModulePositions(0.01, 0, 0)},
                new Rotation2d[]{Rotation2d.kZero, Rotation2d.kZero}
        );
        final OdometrySlipCalculator.OdometrySlipSignals[] secondCallSignals = slipCalculator.calculateStepsSignals(
                new SwerveModulePosition[][]{createModulePositions(0.02, 0, 0)},
                new Rotation2d[]{Rotation2d.kZero}
        );

        assertEquals(1, firstCallSignals.length);
        assertEquals(1, secondCallSignals.length);
        assertEquals(0.01, secondCallSignals[0].stepLengthMeters(), TOLERANCE);
    }

    @Test
    void gyroYawJumpWithoutResetIsCountedAsSlip() {
        calculateStationarySteps(Rotation2d.kZero);
        final OdometrySlipCalculator.OdometrySlipSignals[] signals = calculateStationarySteps(Rotation2d.kCCW_90deg);

        assertEquals(1, signals.length);
        assertEquals(-Math.PI / 2, signals[0].wheelMinusGyroYawRadians(), TOLERANCE);
    }

    @Test
    void gyroYawJumpAfterResetIsNotCountedAsSlip() {
        calculateStationarySteps(Rotation2d.kZero);
        slipCalculator.resetAfterGyroYawChange();

        final OdometrySlipCalculator.OdometrySlipSignals[] callWithJumpSignals = calculateStationarySteps(Rotation2d.kZero, Rotation2d.kCCW_90deg);
        final OdometrySlipCalculator.OdometrySlipSignals[] callAfterJumpSignals = calculateStationarySteps(Rotation2d.kCCW_90deg, Rotation2d.kCCW_90deg);

        assertEquals(0, callWithJumpSignals.length);
        assertEquals(1, callAfterJumpSignals.length);
        assertEquals(0, callAfterJumpSignals[0].wheelMinusGyroYawRadians(), TOLERANCE);
    }

    /**
     * Calculates the steps of odometry updates in which the robot stands still, and only the gyro's yaw changes.
     */
    private OdometrySlipCalculator.OdometrySlipSignals[] calculateStationarySteps(Rotation2d... gyroRotations) {
        final SwerveModulePosition[][] swerveWheelPositions = new SwerveModulePosition[gyroRotations.length][];
        for (int i = 0; i < gyroRotations.length; i++)
            swerveWheelPositions[i] = createModulePositions(0, 0, 0);

        return slipCalculator.calculateStepsSignals(swerveWheelPositions, gyroRotations);
    }

    /**
     * Calculates the signals for a step in which the wheels move exactly as a rigid robot with the given motion would make them move.
     */
    private OdometrySlipCalculator.OdometrySlipSignals calculateForMotion(double dx, double dy, double wheelsDeltaTheta, double gyroDeltaTheta) {
        return slipCalculator.calculate(
                createModulePositions(0, 0, 0),
                createModulePositions(dx, dy, wheelsDeltaTheta),
                Rotation2d.kZero,
                Rotation2d.fromRadians(gyroDeltaTheta)
        );
    }

    /**
     * Creates the module positions after a rigid robot moved by the given amounts, using the small motion model of swerve kinematics.
     */
    private SwerveModulePosition[] createModulePositions(double dx, double dy, double dtheta) {
        final SwerveModulePosition[] positions = new SwerveModulePosition[MODULE_LOCATIONS.length];

        for (int i = 0; i < positions.length; i++) {
            final Translation2d moduleMovement = new Translation2d(
                    dx - dtheta * MODULE_LOCATIONS[i].getY(),
                    dy + dtheta * MODULE_LOCATIONS[i].getX()
            );
            positions[i] = new SwerveModulePosition(moduleMovement.getNorm(), moduleMovement.getAngle());
        }

        return positions;
    }
}
