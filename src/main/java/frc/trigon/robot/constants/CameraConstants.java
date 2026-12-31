package frc.trigon.robot.constants;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import frc.trigon.robot.misc.objectdetection.objectdetectioncamera.ObjectDetectionCamera;
import frc.trigon.robot.poseestimation.apriltagcamera.AprilTagCamera;
import frc.trigon.robot.poseestimation.apriltagcamera.AprilTagCameraConstants;
import frc.trigon.robot.poseestimation.robotposeestimator.StandardDeviations;

public class CameraConstants {
    private static final Transform3d ROBOT_CENTER_TO_OBJECT_DETECTION_CAMERA = new Transform3d(//TODO: AHAHAHAHAH
            new Translation3d(0, 0, 0.8),
            new Rotation3d(0, Units.degreesToRadians(30), 0)
    );

    public static final double OBJECT_POSE_ESTIMATOR_DELETION_THRESHOLD_SECONDS = 0.5;
    public static final ObjectDetectionCamera OBJECT_DETECTION_CAMERA = new ObjectDetectionCamera(
            "ObjectDetectionCamera",
            ROBOT_CENTER_TO_OBJECT_DETECTION_CAMERA
    );

    private static final StandardDeviations APRIL_TAG_CAMERA_STANDARD_DEVIATIONS = new StandardDeviations(
            0.016,
            0.01
    );
    private static final Transform3d//TODO: Measure. They start the calibration, so they need to be within about 5 cm and 5 degrees
            ROBOT_CENTER_TO_FRONT_LEFT_APRIL_TAG_CAMERA = new Transform3d(
            new Translation3d(0, 0, 0),
            new Rotation3d(0, 0, 0)
    ),
            ROBOT_CENTER_TO_FRONT_RIGHT_APRIL_TAG_CAMERA = new Transform3d(
                    new Translation3d(0, 0, 0),
                    new Rotation3d(0, 0, 0)
            ),
            ROBOT_CENTER_TO_REAR_APRIL_TAG_CAMERA = new Transform3d(
                    new Translation3d(0, 0, 0),
                    new Rotation3d(0, 0, 0)
            );
    private static final double
            FRONT_LEFT_APRIL_TAG_CAMERA_TIME_OFFSET_SECONDS = 0,
            FRONT_RIGHT_APRIL_TAG_CAMERA_TIME_OFFSET_SECONDS = 0,
            REAR_APRIL_TAG_CAMERA_TIME_OFFSET_SECONDS = 0;
    public static final AprilTagCamera//TODO: Set each name to the camera's name in PhotonVision
            FRONT_LEFT_APRIL_TAG_CAMERA = new AprilTagCamera(
            AprilTagCameraConstants.AprilTagCameraType.PHOTON_CAMERA,
            "FrontLeftAprilTagCamera",
            ROBOT_CENTER_TO_FRONT_LEFT_APRIL_TAG_CAMERA,
            FRONT_LEFT_APRIL_TAG_CAMERA_TIME_OFFSET_SECONDS,
            APRIL_TAG_CAMERA_STANDARD_DEVIATIONS
    ),
            FRONT_RIGHT_APRIL_TAG_CAMERA = new AprilTagCamera(
                    AprilTagCameraConstants.AprilTagCameraType.PHOTON_CAMERA,
                    "FrontRightAprilTagCamera",
                    ROBOT_CENTER_TO_FRONT_RIGHT_APRIL_TAG_CAMERA,
                    FRONT_RIGHT_APRIL_TAG_CAMERA_TIME_OFFSET_SECONDS,
                    APRIL_TAG_CAMERA_STANDARD_DEVIATIONS
            ),
            REAR_APRIL_TAG_CAMERA = new AprilTagCamera(
                    AprilTagCameraConstants.AprilTagCameraType.PHOTON_CAMERA,
                    "RearAprilTagCamera",
                    ROBOT_CENTER_TO_REAR_APRIL_TAG_CAMERA,
                    REAR_APRIL_TAG_CAMERA_TIME_OFFSET_SECONDS,
                    APRIL_TAG_CAMERA_STANDARD_DEVIATIONS
            );
}