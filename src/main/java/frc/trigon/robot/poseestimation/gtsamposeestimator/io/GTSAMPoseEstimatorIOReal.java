package frc.trigon.robot.poseestimation.gtsamposeestimator.io;

import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.runner.GTSAMAsyncRunner;
import com.levyishai.gtsamlocalizer.runner.RunnerStatus;
import com.levyishai.gtsamlocalizer.runner.SubmitReport;
import frc.trigon.robot.poseestimation.gtsamposeestimator.GTSAMPoseEstimatorIO;
import frc.trigon.robot.poseestimation.gtsamposeestimator.GTSAMPoseEstimatorInputsAutoLogged;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.List;
import java.util.concurrent.CompletableFuture;

/**
 * Runs the GTSAM localizer on a solver thread of its own, so the robot loop never waits for a solve.
 */
public class GTSAMPoseEstimatorIOReal extends GTSAMPoseEstimatorIO {
    private final GTSAMAsyncRunner runner = new GTSAMAsyncRunner();
    private final Path mapFilePath;
    private String mapText = "";
    private boolean isStarted = false;
    private SubmitReport latestSubmitReport = new SubmitReport(false, false);
    private CompletableFuture<List<String>> warningsFuture = null;
    private String[] warnings = new String[0];

    public GTSAMPoseEstimatorIOReal(Path mapFilePath) {
        this.mapFilePath = mapFilePath;
    }

    private static String[] concatenate(String[] first, String[] second) {
        final String[] concatenated = Arrays.copyOf(first, first.length + second.length);
        System.arraycopy(second, 0, concatenated, first.length, second.length);
        return concatenated;
    }

    @Override
    protected void start(GTSAMLocalizerConfig config) {
        warnings = new String[0];
        mapText = readMapText();
        runner.start(config, mapText);
        isStarted = true;
        warningsFuture = runner.getWarnings();
    }

    @Override
    protected void submit(GTSAMCycleBatch batch) {
        latestSubmitReport = runner.submit(batch);
    }

    @Override
    protected void updateInputs(GTSAMPoseEstimatorInputsAutoLogged inputs) {
        final RunnerStatus status = runner.getStatus();
        inputs.isStarted = isStarted;
        inputs.latestResultMessage = status.latestResultMessage() == null ? new byte[0] : status.latestResultMessage();
        inputs.isStalled = status.isStalled();
        inputs.isOverloaded = status.isOverloaded();
        inputs.queueDepth = status.queueDepth();
        inputs.meanSolveTimeSeconds = status.meanSolveTimeSeconds();
        inputs.p99SolveTimeSeconds = status.p99SolveTimeSeconds();
        inputs.maximumSolveTimeSeconds = status.maximumSolveTimeSeconds();
        inputs.droppedVisionCycleCount = status.droppedVisionCycleCount();
        inputs.droppedBatchCount = status.droppedBatchCount();
        inputs.faultCode = status.faultCode().name();
        inputs.faultMessage = status.faultMessage();
        inputs.batchFileError = status.batchFileError();
        inputs.wasVisionDropped = latestSubmitReport.wasVisionDropped();
        inputs.wasBatchDropped = latestSubmitReport.wasBatchDropped();
        inputs.mapText = mapText;
        inputs.warnings = getWarnings();
    }

    @Override
    protected void injectNativeFault() {
        runner.injectNativeFault();
    }

    @Override
    protected void injectSolverDelay(double seconds) {
        runner.injectSolverDelay(seconds);
    }

    @Override
    public void close() {
        runner.close();
    }

    private String[] getWarnings() {
        if (warningsFuture != null && warningsFuture.isDone()) {
            if (!warningsFuture.isCompletedExceptionally())
                warnings = concatenate(warnings, warningsFuture.join().toArray(new String[0]));
            warningsFuture = null;
        }
        return warnings;
    }

    private String readMapText() {
        if (!Files.exists(mapFilePath)) {
            warnings = new String[]{"There is no map file at " + mapFilePath + ", so the field layout is used"};
            return "";
        }
        try {
            return Files.readString(mapFilePath);
        } catch (IOException exception) {
            warnings = new String[]{"The map file " + mapFilePath + " could not be read, so the field layout is used: " + exception};
            return "";
        }
    }
}
