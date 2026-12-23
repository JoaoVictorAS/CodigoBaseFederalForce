package first.robot;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.RobotModeTriggers;

import first.robot.subsystems.drive.SwerveSubsystem;
import yams.commands2.swerve.SwerveInputStream;

public class RobotContainer {
  
  private final CommandXboxController pilot = new CommandXboxController(0);
  private final SwerveSubsystem swerve = new SwerveSubsystem();

  private final SwerveInputStream driveAngularVelocity = swerve.getAngularVelocityStream(
    () -> -pilot.getLeftY(), 
    () -> -pilot.getLeftX(),
    () -> -pilot.getRightX()).withAllianceRelativeControl();
  
  public RobotContainer() {
    configureBindings();
  }

  private void configureBindings() {
    swerve.setDefaultCommand(swerve.driveFieldRelative(driveAngularVelocity));
    RobotModeTriggers.utility().whileTrue(Commands.idle(swerve).withName("Live Tuning"));
    pilot.menu().and(pilot.view()).onTrue(swerve.zeroOdometryHeading());
  }

  public Command getAutonomousCommand() {
    return Commands.print("No autonomous command configured");
  }
}
