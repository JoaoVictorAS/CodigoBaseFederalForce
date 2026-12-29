package first.robot.config;

import first.robot.Constants;

public final class RobotConfig {

  private RobotConfig() {}

  public record DriveHardware(String configDirectory) {}

  public static DriveHardware getDriveHardware() {
    return switch (Constants.ROBOT_TYPE) {
      case COMPETITION -> new DriveHardware("swerve");
    };
  }
}
