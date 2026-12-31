package frc.trigon.robot.poseestimation.gtsamposeestimator;

import com.levyishai.gtsamlocalizer.PoseStandardDeviations;
import com.levyishai.gtsamlocalizer.config.OdometryStepConfig;
import com.levyishai.gtsamlocalizer.config.TagEstimationConfig;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Filesystem;

import java.nio.file.Path;

public class GTSAMPoseEstimatorConstants {
    static final String LOGGING_PATH = "GTSAMPoseEstimator/";
    static final String SHOULD_USE_GTSAM_DASHBOARD_KEY = "GTSAMPoseEstimator/ShouldUseGTSAM";
    static final boolean SHOULD_USE_GTSAM_BY_DEFAULT = true;
    static final String SHOULD_RELEARN_CAMERAS_DASHBOARD_KEY = "GTSAMPoseEstimator/ShouldRelearnCameras";
    /**
     * The saved map the localizer starts from. A missing or unreadable file means the field layout is used, with a logged warning.
     */
    static final Path MAP_FILE_PATH = Filesystem.getDeployDirectory().toPath().resolve("gtsam").resolve("map.txt");
    /**
     * Whether a replay solves the logged batches again (to try new settings) on top of replaying the logged results.
     * Its results are logged under {@link #RESOLVE_LOGGING_PATH}, and the robot keeps using the logged ones.
     */
    static final boolean SHOULD_RESOLVE_IN_REPLAY = false;
    static final String RESOLVE_LOGGING_PATH = LOGGING_PATH + "Resolve/";
    /**
     * Where a re-solving replay writes its batches for the offline tools, or null to write none.
     */
    static final Path RESOLVE_BATCH_FILE_PATH = null;

    /**
     * The localizer starts once every camera has reported its calibration, or after this long with the cameras that have.
     */
    static final double CAMERA_CALIBRATION_TIMEOUT_SECONDS = 10;
    static final TagEstimationConfig TAG_ESTIMATION_CONFIG = new TagEstimationConfig();
    static final double PIXEL_STANDARD_DEVIATION = 1.0;
    /**
     * How far from its configured mount a camera may be while the mounts are relearned: x, y and z, then roll, pitch and yaw. It is wide
     * enough for a camera that was hit.
     */
    static final PoseStandardDeviations RELEARNED_MOUNT_STANDARD_DEVIATIONS = new PoseStandardDeviations(
            0.03, 0.03, 0.03, Math.toRadians(3), Math.toRadians(3), Math.toRadians(3)
    );

    static final PoseStandardDeviations POSE_RESET_STANDARD_DEVIATIONS = new PoseStandardDeviations(
            0.05, 0.05, 0.01, 0.01, 0.01, Math.toRadians(2)
    );
    static final PoseStandardDeviations HEADING_RESET_STANDARD_DEVIATIONS = new PoseStandardDeviations(
            0.25, 0.25, 0.01, 0.01, 0.01, Math.toRadians(1)
    );
    static final double POSE_HISTORY_SECONDS = 1.5;

    /**
     * The odometry noise formula and the gyro jump and collision thresholds. The library's defaults are starting values, to be fitted from
     * logs with the calibration tool's --fit-noise, whose report prints the values as lines to paste into
     * {@link #configureOdometryStepConfig}.
     */
    static final OdometryStepConfig ODOMETRY_STEP_CONFIG = new OdometryStepConfig();

    /**
     * Tags farther from the camera than this are left out of the localizer's frames, since far tags are small in the image and their
     * corners are the least accurate, and so is a camera solve whose frame had one. The distance is estimated from the angle the tag spans in
     * the image, by the camera's reported matrix and {@link #TAG_SIZE_METERS}, so it needs no robot pose (the offline tools use their
     * config's tag sizes and, after an --apply, the refined intrinsics, so their cutoff can differ a little). A robot that sees only tags
     * past it sees none: its health goes DEGRADED, then LOST, and the pose falls back to the other estimator.
     */
    static final double MAXIMUM_TAG_DISTANCE_METERS = 7;
    static final double TAG_SIZE_METERS = Units.inchesToMeters(6.5);

    static {
        configureOdometryStepConfig();
    }

    /**
     * Sets the odometry step config's values that differ from the library's defaults. The calibration tool's --fit-noise report prints
     * them as lines to paste here, with odometryStepConfig renamed to {@link #ODOMETRY_STEP_CONFIG}.
     * <p>
     * The slip rejection's speed gave the most accurate odometry on 32 recorded matches of two robots, and 0.4 to 0.7 is about as good.
     */
    private static void configureOdometryStepConfig() {
        ODOMETRY_STEP_CONFIG.moduleSlipRejectionSpeedMetersPerSecond = 0.5;
    }
}
