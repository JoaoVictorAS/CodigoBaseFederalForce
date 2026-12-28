package frc.robot;

import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveCommands;
import frc.robot.subsystems.drive.DriveIO;
import frc.robot.subsystems.drive.DriveIOSim;
import frc.robot.subsystems.drive.DriveIOYagsl;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.RobotModeTriggers;

public class RobotContainer {

  private final Drive drive;

  private final CommandXboxController driverController = new CommandXboxController(0);

  public RobotContainer() {
    DriveIO driveIO =
        switch (Constants.getMode()) {
          case REAL -> new DriveIOYagsl();
          case SIM -> new DriveIOSim();
          case REPLAY -> new DriveIO() {};
        };

    drive = new Drive(driveIO);

    configureBindings();
  }

  private void configureBindings() {
    drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            drive,
            () -> -driverController.getLeftY(),
            () -> -driverController.getLeftX(),
            () -> -driverController.getRightX()));

    driverController.menu().and(driverController.view()).onTrue(drive.zeroHeadingCommand());

    RobotModeTriggers.utility().whileTrue(DriveCommands.liveTuning(drive));
  }

  public Command getAutonomousCommand() {
    return Commands.none();
  }
}
