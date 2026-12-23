package first.robot;

import org.wpilib.framework.RobotBase;

public class Constants {

    public static final Mode simMode = Mode.SIM;
    public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;
    public static final double loopPeriodSecs = 0.02;

    public enum Mode {
        REAL,
        SIM,
        REPLAY,
    }
}
