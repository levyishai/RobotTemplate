package frc.trigon.robot.poseestimation.gtsamposeestimator;

import com.levyishai.gtsamlocalizer.CycleBatch;
import com.levyishai.gtsamlocalizer.GTSAMLocalizer;
import com.levyishai.gtsamlocalizer.GTSAMLocalizerVersion;
import com.levyishai.gtsamlocalizer.GTSAMSmartPoseProvider;
import com.levyishai.gtsamlocalizer.OdometryStep;
import com.levyishai.gtsamlocalizer.PoseReset;
import com.levyishai.gtsamlocalizer.PoseStandardDeviations;
import com.levyishai.gtsamlocalizer.config.CameraConfig;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.config.TagConfig;
import com.levyishai.gtsamlocalizer.result.EstimationReport;
import com.levyishai.gtsamlocalizer.result.FrameDecision;
import com.levyishai.gtsamlocalizer.result.FrameReport;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import com.levyishai.gtsamlocalizer.result.QuantityEstimate;
import com.levyishai.gtsamlocalizer.result.QuantityKind;
import com.levyishai.gtsamlocalizer.runner.FallbackDecision;
import com.levyishai.gtsamlocalizer.runner.FaultCode;
import com.levyishai.gtsamlocalizer.runner.GTSAMFallbackPolicy;
import com.levyishai.gtsamlocalizer.runner.RunnerStatus;
import com.levyishai.gtsamlocalizer.wireformat.WireFormat;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import frc.trigon.lib.hardware.phoenix6.pigeon2.Pigeon2Signal;
import frc.trigon.robot.RobotContainer;
import frc.trigon.robot.constants.FieldConstants;
import frc.trigon.robot.poseestimation.apriltagcamera.AprilTagCamera;
import frc.trigon.robot.poseestimation.apriltagcamera.AprilTagCameraIO;
import frc.trigon.robot.poseestimation.robotposeestimator.RobotPoseEstimatorConstants;
import frc.trigon.robot.subsystems.swerve.SwerveConstants;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;

/**
 * Runs the GTSAM localizer next to the existing pose estimator, and decides each cycle which of the two poses the robot uses.
 * <p>
 * Every cycle it collects the odometry steps and the cameras' tag frames into one batch, hands the batch to the localizer, and reads back
 * the newest finished result through its IO, which logs it, so a replay makes the same decisions. The localizer's pose is used only while
 * {@link GTSAMFallbackPolicy} says it is usable and the dashboard switch allows it; otherwise the existing estimator's pose is used, and it
 * keeps running all the time, so falling back is instant.
 * <p>
 * When {@link RobotPoseEstimatorConstants#GTSAM_LOCALIZER_ENABLED} is false, {@link #create} returns a disabled instance: every method
 * then does nothing or returns the existing estimator's value, nothing native is loaded, and nothing is logged.
 */
public class GTSAMPoseEstimator implements AutoCloseable {
    private final boolean isEnabled;
    private final AprilTagCamera[] aprilTagCameras;
    private final GTSAMPoseEstimatorIO gtsamPoseEstimatorIO;
    private final GTSAMPoseEstimatorInputsAutoLogged inputs = new GTSAMPoseEstimatorInputsAutoLogged();
    private final GTSAMFallbackPolicy fallbackPolicy = new GTSAMFallbackPolicy();
    private final GTSAMSmartPoseProvider poseProvider = new GTSAMSmartPoseProvider(GTSAMPoseEstimatorConstants.POSE_HISTORY_SECONDS);
    private final OdometryStepBuilder odometryStepBuilder;
    private final LoggedNetworkBoolean shouldUseGTSAM;
    private GTSAMLocalizerConfig config = null;
    private CycleBatch batch = null;
    private long cycleID = 0;
    private PoseReset newestReset = null;
    private double firstCycleTimeSeconds = Double.NaN;
    private GTSAMLocalizerResult latestResult = null;
    private FallbackDecision latestDecision = null;
    private Pose2d gtsamPose = null;
    private boolean isUsingGTSAM = false;
    private double lastCovarianceLogTimeSeconds = Double.NEGATIVE_INFINITY;
    private EstimationReport latestEstimationReport = null;
    private final Map<Integer, double[]> configuredCalibrations = new TreeMap<>();
    private PoseReset resetInSubmittedBatch = null;
    private byte[] decodedResultMessage = null;
    private String hashedMapText = null, mapHash = "";

    private GTSAMPoseEstimator() {
        this.isEnabled = false;
        this.aprilTagCameras = new AprilTagCamera[0];
        this.gtsamPoseEstimatorIO = null;
        this.odometryStepBuilder = null;
        this.shouldUseGTSAM = null;
    }

    private GTSAMPoseEstimator(AprilTagCamera[] aprilTagCameras, GTSAMPoseEstimatorIO gtsamPoseEstimatorIO, Translation2d[] moduleLocations) {
        this.isEnabled = true;
        this.aprilTagCameras = aprilTagCameras;
        this.gtsamPoseEstimatorIO = gtsamPoseEstimatorIO;
        this.odometryStepBuilder = new OdometryStepBuilder(moduleLocations);
        this.shouldUseGTSAM = new LoggedNetworkBoolean(
                GTSAMPoseEstimatorConstants.SHOULD_USE_GTSAM_DASHBOARD_KEY,
                GTSAMPoseEstimatorConstants.SHOULD_USE_GTSAM_BY_DEFAULT
        );
    }

    /**
     * @param aprilTagCameras the cameras whose tag frames the localizer uses, each with its index as its ID
     * @return a running instance, or a disabled one when {@link RobotPoseEstimatorConstants#GTSAM_LOCALIZER_ENABLED} is false
     */
    public static GTSAMPoseEstimator create(AprilTagCamera... aprilTagCameras) {
        if (!RobotPoseEstimatorConstants.GTSAM_LOCALIZER_ENABLED)
            return new GTSAMPoseEstimator();
        return new GTSAMPoseEstimator(aprilTagCameras, GTSAMPoseEstimatorIO.generateIO(), SwerveConstants.KINEMATICS.getModules());
    }

    /**
     * Adds the odometry samples gathered since the previous call. Call it once per cycle, before {@link #update}.
     *
     * @param swerveWheelPositions the module positions of each sample
     * @param gyroRotations        the gyro's yaw at each sample
     * @param timestamps           the time of each sample, on the robot clock
     */
    public void updateOdometry(SwerveModulePosition[][] swerveWheelPositions, Rotation2d[] gyroRotations, double[] timestamps) {
        if (!isEnabled)
            return;

        final List<OdometryStep> steps = odometryStepBuilder.addSamples(
                swerveWheelPositions,
                gyroRotations,
                timestamps,
                getGyroThreadedSignal(Pigeon2Signal.PITCH),
                getGyroThreadedSignal(Pigeon2Signal.ROLL),
                calculateHorizontalAccelerationsG()
        );
        for (OdometryStep step : steps) {
            getBatch().addOdometry(step);
            poseProvider.addOdometry(step);
        }
    }

    /**
     * Runs one cycle: adds the cameras' frames to the cycle's batch, reads the localizer's newest result, decides which pose the robot
     * uses, hands the batch over, and logs. Call it once per cycle, after the cameras updated and after {@link #updateOdometry}.
     *
     * @param existingEstimatorPose the existing estimator's pose this cycle
     */
    public void update(Pose2d existingEstimatorPose) {
        if (!isEnabled)
            return;

        final double cycleTimeSeconds = getCurrentTimeSeconds();
        if (Double.isNaN(firstCycleTimeSeconds))
            firstCycleTimeSeconds = cycleTimeSeconds;
        addCameraInputs();
        if (config == null && shouldStart(cycleTimeSeconds))
            startLocalizer(existingEstimatorPose);
        else if (config != null && hasNewCameraCalibration())
            restartWithNewCameraCalibrations();

        gtsamPoseEstimatorIO.updateInputs(inputs);
        Logger.processInputs(GTSAMPoseEstimatorConstants.LOGGING_PATH + "Inputs", inputs);
        latestResult = decodeResult(inputs.latestResultMessage);
        resendResetOfDroppedBatch();
        latestDecision = fallbackPolicy.update(shouldUseGTSAM.get(), createRunnerStatus());
        if (latestDecision.shouldRestart() && config != null) {
            gtsamPoseEstimatorIO.start(config);
            addReset(existingEstimatorPose, GTSAMPoseEstimatorConstants.POSE_RESET_STANDARD_DEVIATIONS);
        }

        submitBatch();
        gtsamPose = poseProvider.getNewestPose(latestResult).map(Pose3d::toPose2d).orElse(null);
        isUsingGTSAM = latestDecision.isUsingLocalizer() && gtsamPose != null;
        log(existingEstimatorPose, cycleTimeSeconds);
    }

    /**
     * Sets the localizer's pose, for example at the start of autonomous. It discards the localizer's earlier history.
     *
     * @param newPose the robot's pose now
     */
    public void resetPose(Pose2d newPose) {
        if (!isEnabled)
            return;

        odometryStepBuilder.expectGyroJump(getResetTimeSeconds());
        addReset(newPose, GTSAMPoseEstimatorConstants.POSE_RESET_STANDARD_DEVIATIONS);
    }

    /**
     * Sets the localizer's heading, keeping its position.
     *
     * @param newHeading           the robot's heading now
     * @param currentEstimatedPose the robot's estimated pose now, whose position is kept
     */
    public void resetHeading(Rotation2d newHeading, Pose2d currentEstimatedPose) {
        if (!isEnabled)
            return;

        final double translationStandardDeviation = GTSAMPoseEstimatorConstants.HEADING_RESET_TRANSLATION_STANDARD_DEVIATION_METERS;
        final double headingStandardDeviation = GTSAMPoseEstimatorConstants.HEADING_RESET_HEADING_STANDARD_DEVIATION_RADIANS;
        addReset(
                new Pose2d(currentEstimatedPose.getTranslation(), newHeading),
                new PoseStandardDeviations(translationStandardDeviation, translationStandardDeviation, 0.01, 0.01, 0.01, headingStandardDeviation)
        );
    }

    /**
     * @param existingEstimatorPose the existing estimator's pose
     * @return the localizer's pose when the robot uses it, otherwise the existing estimator's pose
     */
    public Pose2d getEstimatedRobotPose(Pose2d existingEstimatorPose) {
        return isUsingGTSAM ? gtsamPose : existingEstimatorPose;
    }

    /**
     * @param timestampSeconds        the time, on the robot clock
     * @param existingEstimatorSample the existing estimator's pose at that time, or null
     * @return the localizer's pose at that time when the robot uses it and odometry covers the time, otherwise the existing estimator's
     */
    public Pose2d samplePoseAtTimestamp(double timestampSeconds, Pose2d existingEstimatorSample) {
        if (!isUsingGTSAM)
            return existingEstimatorSample;
        return poseProvider.getPoseAt(latestResult, timestampSeconds).map(Pose3d::toPose2d).orElse(existingEstimatorSample);
    }

    /**
     * For tests: makes the localizer's next batch fail inside the native code.
     */
    public void injectNativeFault() {
        if (isEnabled)
            gtsamPoseEstimatorIO.injectNativeFault();
    }

    /**
     * For tests: makes the solver take this long for its next batch, which shows as a stall.
     *
     * @param seconds the delay
     */
    public void injectSolverDelay(double seconds) {
        if (isEnabled)
            gtsamPoseEstimatorIO.injectSolverDelay(seconds);
    }

    @Override
    public void close() {
        if (isEnabled)
            gtsamPoseEstimatorIO.close();
    }

    private void addCameraInputs() {
        for (int cameraID = 0; cameraID < aprilTagCameras.length; cameraID++) {
            if (config != null && !config.cameras.containsKey(cameraID))
                continue;
            final AprilTagCamera aprilTagCamera = aprilTagCameras[cameraID];
            CameraInputsConverter.createTagFrames(cameraID, aprilTagCamera.getInputs(), aprilTagCamera.getDynamicCameraTransform())
                    .forEach(getBatch()::addTagFrame);
            CameraInputsConverter.createPoseCandidate(cameraID, aprilTagCamera.getInputs(), aprilTagCamera.getDynamicCameraTransform())
                    .ifPresent(getBatch()::addPoseCandidate);
        }
    }

    /**
     * The localizer starts once every camera has reported its calibration, or after a timeout with the cameras that have, so a camera
     * that never connects cannot keep it off.
     */
    private boolean shouldStart(double cycleTimeSeconds) {
        for (AprilTagCamera aprilTagCamera : aprilTagCameras)
            if (!CameraInputsConverter.hasCalibration(aprilTagCamera.getInputs()))
                return cycleTimeSeconds - firstCycleTimeSeconds >= GTSAMPoseEstimatorConstants.CAMERA_CALIBRATION_TIMEOUT_SECONDS;
        return true;
    }

    /**
     * Starts the localizer. A reset made before the start is stamped with its own time, which may be older than the localizer can use,
     * so it is replaced by one from the existing estimator, which has tracked the robot since that reset.
     */
    private void startLocalizer(Pose2d existingEstimatorPose) {
        config = createConfig();
        gtsamPoseEstimatorIO.start(config);
        if (newestReset != null)
            addReset(existingEstimatorPose, GTSAMPoseEstimatorConstants.POSE_RESET_STANDARD_DEVIATIONS);
    }

    /**
     * @return whether a camera reported a calibration the running localizer does not have: a camera that connected late, or one whose
     * calibration changed. A camera whose calibration disappears (disconnected) keeps the one it had.
     */
    private boolean hasNewCameraCalibration() {
        for (int cameraID = 0; cameraID < aprilTagCameras.length; cameraID++) {
            final AprilTagCameraIO.AprilTagCameraInputs cameraInputs = aprilTagCameras[cameraID].getInputs();
            if (CameraInputsConverter.hasCalibration(cameraInputs) &&
                    !Arrays.equals(configuredCalibrations.get(cameraID), getCalibration(cameraInputs)))
                return true;
        }
        return false;
    }

    /**
     * Restarts the localizer with the new calibrations, from its own newest pose when it has one.
     */
    private void restartWithNewCameraCalibrations() {
        final Pose2d currentPose = gtsamPose;
        config = createConfig();
        gtsamPoseEstimatorIO.start(config);
        if (currentPose != null)
            addReset(currentPose, GTSAMPoseEstimatorConstants.POSE_RESET_STANDARD_DEVIATIONS);
    }

    private double[] getCalibration(AprilTagCameraIO.AprilTagCameraInputs cameraInputs) {
        final double[] calibration = Arrays.copyOf(cameraInputs.cameraMatrix, cameraInputs.cameraMatrix.length + cameraInputs.distortionCoefficients.length);
        System.arraycopy(cameraInputs.distortionCoefficients, 0, calibration, cameraInputs.cameraMatrix.length, cameraInputs.distortionCoefficients.length);
        return calibration;
    }

    private GTSAMLocalizerResult decodeResult(byte[] resultMessage) {
        if (resultMessage.length == 0)
            return null;
        if (resultMessage == decodedResultMessage)
            return latestResult;
        decodedResultMessage = resultMessage;
        try {
            return WireFormat.decodeResult(resultMessage);
        } catch (RuntimeException exception) {
            Logger.recordOutput(GTSAMPoseEstimatorConstants.LOGGING_PATH + "ResultDecodingError", exception.toString());
            return null;
        }
    }

    /**
     * The runner reports a batch it dropped (its queue was full) in the next cycle's inputs. A reset in that batch never reached the
     * localizer, so it goes into this cycle's batch again.
     */
    private void resendResetOfDroppedBatch() {
        if (inputs.wasBatchDropped && resetInSubmittedBatch != null) {
            getBatch().addReset(resetInSubmittedBatch);
            poseProvider.addReset(cycleID, resetInSubmittedBatch);
        }
        resetInSubmittedBatch = null;
    }

    private GTSAMLocalizerConfig createConfig() {
        final GTSAMLocalizerConfig newConfig = GTSAMLocalizerConfig.createFromLayout(FieldConstants.APRIL_TAG_FIELD_LAYOUT);
        newConfig.tags.clear();
        for (Map.Entry<Integer, Pose3d> entry : FieldConstants.TAG_ID_TO_POSE.entrySet())
            newConfig.tags.put(entry.getKey(), new TagConfig(entry.getValue()));
        newConfig.tagEstimation = GTSAMPoseEstimatorConstants.TAG_ESTIMATION_CONFIG;

        for (int cameraID = 0; cameraID < aprilTagCameras.length; cameraID++) {
            final AprilTagCamera aprilTagCamera = aprilTagCameras[cameraID];
            if (CameraInputsConverter.hasCalibration(aprilTagCamera.getInputs()))
                configuredCalibrations.put(cameraID, getCalibration(aprilTagCamera.getInputs()));
            final double[] calibration = configuredCalibrations.get(cameraID);
            if (calibration == null)
                continue;
            final CameraConfig cameraConfig = new CameraConfig();
            cameraConfig.robotToCamera = aprilTagCamera.getDynamicCameraTransform().get3dRobotCenterToCamera(0);
            cameraConfig.setIntrinsics(Arrays.copyOfRange(calibration, 0, 9), Arrays.copyOfRange(calibration, 9, 17));
            cameraConfig.pixelStandardDeviation = GTSAMPoseEstimatorConstants.PIXEL_STANDARD_DEVIATION;
            newConfig.cameras.put(cameraID, cameraConfig);
        }
        return newConfig;
    }

    /**
     * Hands the cycle's batch to the localizer once it started. Before that, the batch is dropped, except for its newest reset, which
     * waits for the first batch the localizer gets.
     */
    private void submitBatch() {
        final CycleBatch closedBatch = getBatch();
        batch = null;
        cycleID++;
        if (config != null) {
            gtsamPoseEstimatorIO.submit(closedBatch);
            resetInSubmittedBatch = closedBatch.getResets().isEmpty() ? null : closedBatch.getResets().get(closedBatch.getResets().size() - 1);
            newestReset = null;
        } else if (newestReset != null) {
            getBatch().addReset(newestReset);
            poseProvider.addReset(cycleID, newestReset);
        }
    }

    /**
     * Adds a reset to the cycle's batch, stamped with the newest odometry time, since the pose it sets is the robot's pose at the newest
     * odometry sample. The robot's pose takes it at once, so code that resets and then reads the pose gets the new one.
     */
    private void addReset(Pose2d pose, PoseStandardDeviations standardDeviations) {
        final PoseReset reset = new PoseReset(getResetTimeSeconds(), new Pose3d(pose), standardDeviations);
        getBatch().addReset(reset);
        poseProvider.addReset(cycleID, reset);
        newestReset = reset;
        if (isUsingGTSAM)
            gtsamPose = pose;
    }

    private double getResetTimeSeconds() {
        return poseProvider.getNewestOdometryTimeSeconds().orElse(getCurrentTimeSeconds());
    }

    private CycleBatch getBatch() {
        if (batch == null)
            batch = new CycleBatch(cycleID, getCurrentTimeSeconds());
        return batch;
    }

    private RunnerStatus createRunnerStatus() {
        return new RunnerStatus(
                latestResult,
                inputs.latestResultMessage,
                inputs.isStalled,
                inputs.isOverloaded,
                inputs.queueDepth,
                inputs.meanSolveTimeSeconds,
                inputs.p99SolveTimeSeconds,
                inputs.maximumSolveTimeSeconds,
                inputs.droppedVisionCycleCount,
                inputs.droppedBatchCount,
                parseFaultCode(inputs.faultCode),
                inputs.faultMessage,
                inputs.batchFileError
        );
    }

    private FaultCode parseFaultCode(String faultCodeName) {
        if (faultCodeName == null)
            return FaultCode.UNEXPECTED_EXCEPTION;
        try {
            return FaultCode.valueOf(faultCodeName);
        } catch (IllegalArgumentException exception) {
            return FaultCode.UNEXPECTED_EXCEPTION;
        }
    }

    private String getMapHash() {
        if (!inputs.mapText.equals(hashedMapText)) {
            hashedMapText = inputs.mapText;
            mapHash = GTSAMLocalizer.calculateMapHash(hashedMapText);
        }
        return mapHash;
    }

    private double[] getGyroThreadedSignal(Pigeon2Signal signal) {
        final double[] values = RobotContainer.SWERVE.getThreadedGyroSignal(signal);
        return values == null ? new double[0] : values;
    }

    private double[] calculateHorizontalAccelerationsG() {
        final double[] accelerationsX = getGyroThreadedSignal(Pigeon2Signal.ACCELERATION_X);
        final double[] accelerationsY = getGyroThreadedSignal(Pigeon2Signal.ACCELERATION_Y);
        final double[] horizontalAccelerations = new double[Math.min(accelerationsX.length, accelerationsY.length)];
        for (int i = 0; i < horizontalAccelerations.length; i++)
            horizontalAccelerations[i] = Math.hypot(accelerationsX[i], accelerationsY[i]);
        return horizontalAccelerations;
    }

    private double getCurrentTimeSeconds() {
        return Logger.getTimestamp() / 1e6;
    }

    private void log(Pose2d existingEstimatorPose, double cycleTimeSeconds) {
        final String path = GTSAMPoseEstimatorConstants.LOGGING_PATH;
        Logger.recordOutput(path + "IsUsingGTSAM", isUsingGTSAM);
        Logger.recordOutput(path + "FallbackReason", latestDecision.reason().name());
        Logger.recordOutput(path + "RestartCount", fallbackPolicy.getRestartCount());
        Logger.recordOutput(path + "IsWaitingForCameraCalibration", config == null);
        Logger.recordOutput(path + "ConfiguredCameraIDs", configuredCalibrations.keySet().stream().mapToInt(Integer::intValue).toArray());
        Logger.recordOutput(path + "LibraryVersion", GTSAMLocalizerVersion.VERSION);
        Logger.recordOutput(path + "MapHash", getMapHash());
        Logger.recordOutput(path + "OdometryQuality/KinematicResidualMeters", odometryStepBuilder.getLatestKinematicResidualMeters());
        Logger.recordOutput(path + "OdometryQuality/YawMismatchRadians", odometryStepBuilder.getLatestYawMismatchRadians());
        Logger.recordOutput(path + "OdometryQuality/IsCollisionDetected", odometryStepBuilder.wasCollisionDetected());
        Logger.recordOutput(path + "OdometryQuality/DroppedSampleCount", odometryStepBuilder.getDroppedSampleCount());
        Logger.recordOutput(path + "OdometryQuality/GyroJumpCount", odometryStepBuilder.getGyroJumpCount());
        Logger.recordOutput(path + "HasPose", gtsamPose != null);
        if (gtsamPose != null) {
            Logger.recordOutput(path + "Pose", gtsamPose);
            Logger.recordOutput(path + "DistanceFromExistingEstimatorMeters", gtsamPose.getTranslation().getDistance(existingEstimatorPose.getTranslation()));
            Logger.recordOutput(path + "HeadingDifferenceFromExistingEstimatorDegrees", gtsamPose.getRotation().minus(existingEstimatorPose.getRotation()).getDegrees());
        }
        if (latestResult != null)
            logResult(path, cycleTimeSeconds);
    }

    private void logResult(String path, double cycleTimeSeconds) {
        Logger.recordOutput(path + "Health", latestResult.health().name());
        Logger.recordOutput(path + "IsFaulted", latestResult.isFaulted());
        Logger.recordOutput(path + "SecondsSinceLastAcceptedFrame", latestResult.secondsSinceLastAcceptedFrame());
        Logger.recordOutput(path + "PositionStandardDeviationsMeters", new double[]{
                latestResult.fieldXStandardDeviationMeters(), latestResult.fieldYStandardDeviationMeters()
        });
        Logger.recordOutput(path + "HeadingStandardDeviationRadians", latestResult.headingStandardDeviationRadians());
        Logger.recordOutput(path + "CovarianceAgeSeconds", latestResult.covarianceAgeSeconds());
        Logger.recordOutput(path + "ReinitCount", latestResult.reinitCount());
        Logger.recordOutput(path + "VariableCount", latestResult.variableCount());
        Logger.recordOutput(path + "FactorCount", latestResult.factorCount());
        logFrameReports(path, latestResult.frameReports());
        if (!latestResult.reinitEvents().isEmpty())
            Logger.recordOutput(path + "LatestReinitPose", latestResult.reinitEvents().get(latestResult.reinitEvents().size() - 1).newPose());
        if (latestResult.hasCovariance() && cycleTimeSeconds - lastCovarianceLogTimeSeconds >= GTSAMPoseEstimatorConstants.COVARIANCE_LOGGING_INTERVAL_SECONDS) {
            Logger.recordOutput(path + "Covariance", latestResult.covariance().stream().mapToDouble(Double::doubleValue).toArray());
            lastCovarianceLogTimeSeconds = cycleTimeSeconds;
        }
        latestResult.estimationReport().ifPresent(report -> latestEstimationReport = report);
        if (latestEstimationReport != null)
            logMap(path + "Map/", latestEstimationReport);
    }

    private void logFrameReports(String path, List<FrameReport> frameReports) {
        int acceptedFrameCount = 0;
        for (FrameReport frameReport : frameReports)
            if (frameReport.decision() == FrameDecision.ACCEPTED)
                acceptedFrameCount++;
        Logger.recordOutput(path + "AcceptedFrameCount", acceptedFrameCount);
        Logger.recordOutput(path + "RejectedFrameCount", frameReports.size() - acceptedFrameCount);
    }

    /**
     * Logs the learned tag poses, for AdvantageScope's 3D field, and how far each moved from where it started.
     */
    private void logMap(String path, EstimationReport report) {
        final List<Pose3d> tagPoses = new ArrayList<>();
        final List<Integer> tagIDs = new ArrayList<>();
        final List<Double> tagShiftsMeters = new ArrayList<>();
        for (QuantityEstimate estimate : report.quantities()) {
            if (estimate.kind() != QuantityKind.TAG_POSE)
                continue;
            final Pose3d tagPose = toPose3d(estimate.value());
            tagPoses.add(tagPose);
            tagIDs.add(estimate.id());
            tagShiftsMeters.add(tagPose.getTranslation().getDistance(toPose3d(estimate.startValue()).getTranslation()));
        }
        Logger.recordOutput(path + "TagPoses", tagPoses.toArray(new Pose3d[0]));
        Logger.recordOutput(path + "TagIDs", tagIDs.stream().mapToInt(Integer::intValue).toArray());
        Logger.recordOutput(path + "TagShiftsMeters", tagShiftsMeters.stream().mapToDouble(Double::doubleValue).toArray());
    }

    private Pose3d toPose3d(List<Double> pose) {
        return new Pose3d(pose.get(0), pose.get(1), pose.get(2), new Rotation3d(pose.get(3), pose.get(4), pose.get(5)));
    }
}
