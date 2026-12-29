package frc.trigon.robot.constants;

import frc.trigon.lib.hardware.RobotHardwareStats;
import frc.trigon.robot.Robot;

public class RobotConstants {
    /**
     * The test robot has no CANivore: its swerve is on the roboRIO's own CAN bus, whose name is empty.
     */
    public static final String CANIVORE_NAME = "";
    public static final String LOGGING_PATH = Robot.IS_REAL ? "/media/sda1/akitlogs/" : "logs/akitLogs";
    private static final RobotHardwareStats.ReplayType REPLAY_TYPE = RobotHardwareStats.ReplayType.NONE;
    private static final double PERIODIC_TIME_SECONDS = 0.02;

    public static void init() {
        RobotHardwareStats.setCurrentRobotStats(Robot.IS_REAL, REPLAY_TYPE);
        RobotHardwareStats.setPeriodicTimeSeconds(PERIODIC_TIME_SECONDS);
    }
}
