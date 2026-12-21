package frc.trigon.robot.poseestimation.gtsamposeestimator;

import com.levyishai.gtsamlocalizer.PoseStandardDeviations;
import com.levyishai.gtsamlocalizer.config.TagEstimationConfig;
import edu.wpi.first.wpilibj.Filesystem;

import java.nio.file.Path;

public class GTSAMPoseEstimatorConstants {
    static final String LOGGING_PATH = "GTSAMPoseEstimator/";
    static final String SHOULD_USE_GTSAM_DASHBOARD_KEY = "GTSAMPoseEstimator/ShouldUseGTSAM";
    static final boolean SHOULD_USE_GTSAM_BY_DEFAULT = true;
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

    static final PoseStandardDeviations POSE_RESET_STANDARD_DEVIATIONS = new PoseStandardDeviations(
            0.05, 0.05, 0.01, 0.01, 0.01, Math.toRadians(2)
    );
    static final double HEADING_RESET_TRANSLATION_STANDARD_DEVIATION_METERS = 0.25;
    static final double HEADING_RESET_HEADING_STANDARD_DEVIATION_RADIANS = Math.toRadians(1);
    static final double POSE_HISTORY_SECONDS = 1.5;
    static final double COVARIANCE_LOGGING_INTERVAL_SECONDS = 0.1;

    /**
     * The odometry noise formula's starting values, to be fitted from logs. The floors grow with the square root of a step's duration, so
     * they do not depend on the odometry rate; the other terms are per step.
     */
    static final double
            ODOMETRY_TRANSLATION_STANDARD_DEVIATION_FLOOR_METERS_PER_SQUARE_ROOT_SECOND = 0.003,
            ODOMETRY_TRANSLATION_STANDARD_DEVIATION_PER_METER = 0.02,
            ODOMETRY_KINEMATIC_RESIDUAL_GAIN = 1,
            ODOMETRY_YAW_MISMATCH_GAIN_METERS_PER_RADIAN = 0.1,
            ODOMETRY_ROTATION_STANDARD_DEVIATION_FLOOR_RADIANS_PER_SQUARE_ROOT_SECOND = 0.0015,
            ODOMETRY_ROTATION_STANDARD_DEVIATION_PER_RADIAN = 0.01;
    /**
     * A step whose wheel and gyro yaw changes differ by more than the unexpected threshold, or by more than the expected threshold within
     * the window after a pose reset sets the gyro, is a gyro jump: it takes its rotation from the wheels, with this added uncertainty.
     */
    static final double
            UNEXPECTED_GYRO_JUMP_THRESHOLD_RADIANS = 0.5,
            EXPECTED_GYRO_JUMP_THRESHOLD_RADIANS = Math.toRadians(3),
            EXPECTED_GYRO_JUMP_WINDOW_SECONDS = 0.25,
            GYRO_JUMP_ROTATION_STANDARD_DEVIATION_RADIANS = Math.toRadians(2);
    static final double
            COLLISION_HORIZONTAL_ACCELERATION_THRESHOLD_G = 2,
            COLLISION_TILT_THRESHOLD_DEGREES = 5,
            COLLISION_HOLD_SECONDS = 0.25,
            COLLISION_STANDARD_DEVIATION_FACTOR = 10;
}
