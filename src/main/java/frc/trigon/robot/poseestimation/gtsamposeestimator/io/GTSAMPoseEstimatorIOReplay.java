package frc.trigon.robot.poseestimation.gtsamposeestimator.io;

import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import com.levyishai.gtsamlocalizer.runner.GTSAMInlineRunner;
import com.levyishai.gtsamlocalizer.runner.RunnerStatus;
import frc.trigon.robot.poseestimation.gtsamposeestimator.GTSAMPoseEstimatorIO;
import frc.trigon.robot.poseestimation.gtsamposeestimator.GTSAMPoseEstimatorInputsAutoLogged;
import org.littletonrobotics.junction.Logger;

import java.nio.file.Path;

/**
 * The GTSAM localizer's IO in replay. The logged inputs drive the robot code as they did when the log was recorded. When re-solving, it
 * also solves the logged batches again, one per cycle, on the replay's own thread, and logs those results as outputs, for trying new
 * settings on a log. The robot code keeps using the logged results either way, so the replay stays faithful to the log.
 */
public class GTSAMPoseEstimatorIOReplay extends GTSAMPoseEstimatorIO {
    private final boolean shouldResolve;
    private final String resolveLoggingPath;
    private final Path batchFilePath;
    private GTSAMInlineRunner runner = null;
    private GTSAMLocalizerConfig config = null;
    private GTSAMPoseEstimatorInputsAutoLogged loggedInputs = null;

    public GTSAMPoseEstimatorIOReplay(boolean shouldResolve, String resolveLoggingPath, Path batchFilePath) {
        this.shouldResolve = shouldResolve;
        this.resolveLoggingPath = resolveLoggingPath;
        this.batchFilePath = batchFilePath;
    }

    @Override
    protected void start(GTSAMLocalizerConfig config) {
        this.config = config;
        if (runner != null) {
            runner.close();
            runner = null;
        }
    }

    @Override
    protected void submit(GTSAMCycleBatch batch) {
        if (!shouldResolve || config == null || loggedInputs == null)
            return;
        if (runner == null)
            startRunner();

        runner.submit(batch);
        logResult(runner.getStatus());
    }

    @Override
    protected void updateInputs(GTSAMPoseEstimatorInputsAutoLogged inputs) {
        loggedInputs = inputs;
    }

    @Override
    public void close() {
        if (runner != null)
            runner.close();
    }

    private void startRunner() {
        runner = new GTSAMInlineRunner();
        runner.start(config, loggedInputs.mapText);
        if (batchFilePath != null)
            runner.startWritingBatches(batchFilePath);
    }

    private void logResult(RunnerStatus status) {
        final GTSAMLocalizerResult result = status.latestResult();
        Logger.recordOutput(resolveLoggingPath + "FaultCode", status.faultCode().name());
        Logger.recordOutput(resolveLoggingPath + "SolveTimeSeconds", status.maximumSolveTimeSeconds());
        if (result == null)
            return;
        Logger.recordOutput(resolveLoggingPath + "HasPose", result.hasPose());
        Logger.recordOutput(resolveLoggingPath + "Health", result.health().name());
        if (result.hasPose())
            Logger.recordOutput(resolveLoggingPath + "Pose", result.fieldToRobot().toPose2d());
    }
}
