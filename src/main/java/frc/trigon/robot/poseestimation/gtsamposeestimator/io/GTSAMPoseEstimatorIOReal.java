package frc.trigon.robot.poseestimation.gtsamposeestimator.io;

import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.runner.GTSAMAsyncRunner;
import frc.trigon.robot.poseestimation.gtsamposeestimator.GTSAMPoseEstimatorIO;
import frc.trigon.robot.poseestimation.gtsamposeestimator.GTSAMPoseEstimatorInputsAutoLogged;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.CompletableFuture;

/**
 * Runs the GTSAM localizer on a solver thread of its own, so the robot loop never waits for a solve.
 */
public class GTSAMPoseEstimatorIOReal extends GTSAMPoseEstimatorIO {
    private final GTSAMAsyncRunner runner = new GTSAMAsyncRunner();
    private final Path mapFilePath;
    private final List<String> warnings = new ArrayList<>();
    private String mapText = "";
    private CompletableFuture<List<String>> warningsFuture = null;

    public GTSAMPoseEstimatorIOReal(Path mapFilePath) {
        this.mapFilePath = mapFilePath;
    }

    @Override
    protected void start(GTSAMLocalizerConfig config) {
        warnings.clear();
        mapText = readMapText();
        runner.start(config, mapText);
        warningsFuture = runner.getWarnings();
    }

    @Override
    protected void submit(GTSAMCycleBatch batch) {
        runner.submit(batch);
    }

    @Override
    protected void updateInputs(GTSAMPoseEstimatorInputsAutoLogged inputs) {
        inputs.status = runner.getStatus();
        inputs.mapText = mapText;
        inputs.warnings = getWarnings();
    }

    @Override
    public void close() {
        runner.close();
    }

    /**
     * @return the map file's warnings and, once the runner has them, the localizer's warnings about its config and map
     */
    private String[] getWarnings() {
        if (warningsFuture != null && warningsFuture.isDone()) {
            if (!warningsFuture.isCompletedExceptionally())
                warnings.addAll(warningsFuture.join());
            warningsFuture = null;
        }
        return warnings.toArray(new String[0]);
    }

    private String readMapText() {
        if (!Files.exists(mapFilePath)) {
            warnings.add("There is no map file at " + mapFilePath + ", so the field layout is used");
            return "";
        }
        try {
            return Files.readString(mapFilePath);
        } catch (IOException exception) {
            warnings.add("The map file " + mapFilePath + " could not be read, so the field layout is used: " + exception);
            return "";
        }
    }
}
