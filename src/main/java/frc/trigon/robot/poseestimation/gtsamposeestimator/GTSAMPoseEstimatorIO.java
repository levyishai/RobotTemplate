package frc.trigon.robot.poseestimation.gtsamposeestimator;

import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import frc.trigon.lib.hardware.RobotHardwareStats;
import frc.trigon.robot.poseestimation.gtsamposeestimator.io.GTSAMPoseEstimatorIOReal;
import frc.trigon.robot.poseestimation.gtsamposeestimator.io.GTSAMPoseEstimatorIOReplay;
import frc.trigon.robot.poseestimation.robotposeestimator.RobotPoseEstimatorConstants;
import org.littletonrobotics.junction.AutoLog;

/**
 * The GTSAM localizer's IO. The real IO runs the localizer on a solver thread, so which result is finished in a given cycle depends on
 * timing, and that is why the runner's status is a logged input. In replay, the logged status is read back instead. This base IO does
 * nothing, and is the one used when {@link RobotPoseEstimatorConstants#GTSAM_LOCALIZER_ENABLED} is false.
 */
public class GTSAMPoseEstimatorIO implements AutoCloseable {
    static GTSAMPoseEstimatorIO generateIO() {
        if (!RobotPoseEstimatorConstants.GTSAM_LOCALIZER_ENABLED)
            return new GTSAMPoseEstimatorIO();
        if (RobotHardwareStats.isReplay())
            return new GTSAMPoseEstimatorIOReplay(
                    GTSAMPoseEstimatorConstants.SHOULD_RESOLVE_IN_REPLAY,
                    GTSAMPoseEstimatorConstants.RESOLVE_LOGGING_PATH,
                    GTSAMPoseEstimatorConstants.RESOLVE_BATCH_FILE_PATH
            );
        return new GTSAMPoseEstimatorIOReal(GTSAMPoseEstimatorConstants.MAP_FILE_PATH);
    }

    /**
     * Starts the localizer, replacing a running one.
     *
     * @param config the localizer's settings
     */
    protected void start(GTSAMLocalizerConfig config) {
    }

    /**
     * Hands over one cycle's batch.
     *
     * @param batch the cycle's batch
     */
    protected void submit(GTSAMCycleBatch batch) {
    }

    protected void updateInputs(GTSAMPoseEstimatorInputsAutoLogged inputs) {
    }

    @Override
    public void close() {
    }

    @AutoLog
    public static class GTSAMPoseEstimatorInputs {
        public byte[] latestResultMessage = new byte[0];
        public boolean isStalled = false;
        public boolean isOverloaded = false;
        public int queueDepth = 0;
        public double meanSolveTimeSeconds = 0;
        public double p99SolveTimeSeconds = 0;
        public double maximumSolveTimeSeconds = 0;
        public long droppedVisionCycleCount = 0;
        public long droppedBatchCount = 0;
        public String faultCode = "NONE";
        public String faultMessage = "";
        public String batchFileError = "";
        public boolean wasBatchDropped = false;
        public String mapText = "";
        public String[] warnings = new String[0];
    }
}
