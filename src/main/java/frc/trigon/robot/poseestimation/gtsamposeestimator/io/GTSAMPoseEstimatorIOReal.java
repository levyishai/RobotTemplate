package frc.trigon.robot.poseestimation.gtsamposeestimator.io;

import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.runner.GTSAMAsyncRunner;
import frc.trigon.robot.poseestimation.gtsamposeestimator.GTSAMPoseEstimatorIO;
import frc.trigon.robot.poseestimation.gtsamposeestimator.GTSAMPoseEstimatorInputsAutoLogged;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.CompletableFuture;

/**
 * Runs the GTSAM localizer on a solver thread of its own, so the robot loop never waits for a solve.
 */
public class GTSAMPoseEstimatorIOReal extends GTSAMPoseEstimatorIO {
    private final GTSAMAsyncRunner runner = new GTSAMAsyncRunner();
    private final List<String> warnings = new ArrayList<>();
    private CompletableFuture<List<String>> warningsFuture = null;

    @Override
    protected void start(GTSAMLocalizerConfig config) {
        warnings.clear();
        runner.start(config, "");
        warningsFuture = runner.getWarnings();
    }

    @Override
    protected void submit(GTSAMCycleBatch batch) {
        runner.submit(batch);
    }

    @Override
    protected void updateInputs(GTSAMPoseEstimatorInputsAutoLogged inputs) {
        inputs.status = runner.getStatus();
        inputs.warnings = getWarnings();
    }

    @Override
    public void close() {
        runner.close();
    }

    /**
     * @return the localizer's warnings about its config, once the runner has them
     */
    private String[] getWarnings() {
        if (warningsFuture != null && warningsFuture.isDone()) {
            if (!warningsFuture.isCompletedExceptionally())
                warnings.addAll(warningsFuture.join());
            warningsFuture = null;
        }
        return warnings.toArray(new String[0]);
    }
}
