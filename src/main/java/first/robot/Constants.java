package first.robot;

import org.wpilib.framework.RobotBase;

import first.robot.config.RobotType;

public class Constants {

    public static final Mode simMode = Mode.SIM;
    public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;
    public static final double loopPeriodSecs = 0.02;

    public static final RobotType ROBOT_TYPE = RobotType.COMPETITION;

    public enum Mode {
        REAL,
        SIM,
        REPLAY,
    }
}
