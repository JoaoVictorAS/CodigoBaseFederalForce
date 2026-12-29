package first.robot.subsystems.drive;

import java.util.function.DoubleSupplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;

public final class DriveCommands {

  private DriveCommands() {}

  public static Command joystickDrive(
      Drive drive, DoubleSupplier forward, DoubleSupplier left, DoubleSupplier rotation) {
    return Commands.run(
            () -> {
              double direction = isRedAlliance() ? -1.0 : 1.0;
              double maxSpeed = direction * DriveConstants.MAX_SPEED_METERS_PER_SECOND;

              drive.driveFieldRelative(
                  new ChassisVelocities(
                      applyDeadband(forward) * maxSpeed,
                      applyDeadband(left) * maxSpeed,
                      applyDeadband(rotation)
                          * DriveConstants.MAX_ANGULAR_SPEED_RADIANS_PER_SECOND));
            },
            drive)
        .withName("JoystickDrive");
  }

  public static Command liveTuning(Drive drive) {
    return drive.stopCommand().andThen(Commands.idle(drive)).withName("LiveTuning");
  }

  private static double applyDeadband(DoubleSupplier axis) {
    return MathUtil.applyDeadband(axis.getAsDouble(), DriveConstants.JOYSTICK_DEADBAND_PERCENT);
  }

  private static boolean isRedAlliance() {
    return MatchState.getAlliance().filter(alliance -> alliance == Alliance.RED).isPresent();
  }
}
