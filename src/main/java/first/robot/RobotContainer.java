package first.robot;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.RobotModeTriggers;

import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.drive.GyroIO;
import first.robot.subsystems.drive.GyroIOPigeon2;
import first.robot.subsystems.drive.GyroIOSim;
import first.robot.subsystems.vision.VisionConstants;
import first.robot.subsystems.vision.VisionIO;
import first.robot.subsystems.vision.VisionIOLimelight;
import yams.commands2.swerve.SwerveInputStream;

public class RobotContainer {
  
  private final CommandXboxController pilot = new CommandXboxController(0);
  private final Drive swerve = new Drive();

  private final SwerveInputStream driveAngularVelocity = swerve.getAngularVelocityStream(
    () -> -pilot.getLeftY(), 
    () -> -pilot.getLeftX(),
    () -> -pilot.getRightX()).withAllianceRelativeControl();
  
  public RobotContainer() {
    switch (Constants.currentMode) {
      case REAL:
        new VisionIOLimelight(VisionConstants.LIMELIGHT_01, swerve::getRotation);
        new GyroIOPigeon2();
        break;
      
      case SIM:
        // new VisionIOSim(VisionConstants.LIMELIGHT_01, VisionConstants.POSE_LIMELIGHT_01_ROBOT, swerve::getSimPose);
        new GyroIOSim(() -> swerve.getSimPose().getRotation());
        break;
      
      case REPLAY:
        new VisionIO() {};
        new GyroIO() {};

    }
    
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
