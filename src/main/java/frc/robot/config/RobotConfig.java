package frc.robot.config;

import frc.robot.Constants;

public final class RobotConfig {

  private RobotConfig() {}

  public record DriveHardware(String configDirectory) {}

  public static DriveHardware getDriveHardware() {
    return switch (Constants.ROBOT_TYPE) {
      case COMPETITION -> new DriveHardware("swerve");
    };
  }
}
