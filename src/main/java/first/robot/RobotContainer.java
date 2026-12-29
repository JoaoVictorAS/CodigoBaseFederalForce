package first.robot;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.RobotModeTriggers;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.littletonrobotics.junction.Logger;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.util.PathPlannerLogging;

import first.robot.commands.Align;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.drive.DriveCommands;
import first.robot.subsystems.drive.DriveIO;
import first.robot.subsystems.drive.DriveIOSim;
import first.robot.subsystems.drive.DriveIOYagsl;
import first.robot.subsystems.drive.GyroIO;
import first.robot.subsystems.drive.GyroIOPigeon2;
import first.robot.subsystems.drive.GyroIOSim;
import first.robot.subsystems.vision.Vision;
import first.robot.subsystems.vision.VisionConstants;
import first.robot.subsystems.vision.VisionIO;
import first.robot.subsystems.vision.VisionIOLimelight;

public class RobotContainer {
  
  private final CommandXboxController pilot = new CommandXboxController(0);
  Drive swerve;
  RobotConfig config;

  Vision vision;
  
  public RobotContainer() {
    switch (Constants.currentMode) {
      case REAL:
        swerve = new Drive(new DriveIOYagsl());
        vision = new Vision(swerve::addVisionMeasurement, new VisionIOLimelight(VisionConstants.LIMELIGHT_01, swerve::getRotation), new VisionIOLimelight(VisionConstants.LIMELIGHT_02, swerve::getRotation));
        new GyroIOPigeon2();
        break;
      
      case SIM:
        swerve = new Drive(new DriveIOSim());
        vision = new Vision(swerve::addVisionMeasurement, new VisionIO() {}, new VisionIO() {});
        new GyroIOSim(() -> swerve.getSimPose().getRotation());
        break;
      
      case REPLAY:
        vision = new Vision(swerve::addVisionMeasurement, new VisionIO() {}, new VisionIO() {});
        new GyroIO() {};
        new DriveIO() {};
        break;
      
      default:
        vision = new Vision(swerve::addVisionMeasurement, new VisionIO() {}, new VisionIO() {});
        new GyroIO() {};
        new DriveIO() {};
        break;
    }

    configureAutoBuilder();
    
    configureBindings();
  }

  private void configureAutoBuilder() {
    try { 
      config = RobotConfig.fromGUISettings();
    } catch (Exception e) {
      throw new RuntimeException("Configure o robo no pathplanner", e );
    }
    
    AutoBuilder.configure(swerve::getPose, swerve::resetPose, swerve::getRobotRelativeSpeeds, swerve::runVelocity, new PPHolonomicDriveController(new PIDConstants(5.0,0.0,0.0), new PIDConstants(5.0,0.0,0.0)), config, () -> MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED, swerve);
  
    PathPlannerLogging.setLogActivePathCallback(poses -> Logger.recordOutput("Align/ActivePath", poses.toArray(new Pose2d[0])));
    PathPlannerLogging.setLogTargetPoseCallback(pose -> Logger.recordOutput("Align/PathTarget", pose));
  
  }

  private void configureBindings() {
    swerve.setDefaultCommand(DriveCommands.joystickDrive(swerve, () -> -pilot.getLeftY(), () -> -pilot.getLeftX(), () -> -pilot.getRightX()));
    RobotModeTriggers.utility().whileTrue(DriveCommands.liveTuning(swerve));
    pilot.menu().and(pilot.view()).onTrue(swerve.zeroOdometryHeading());

    pilot.leftBumper().whileTrue(Align.alignToNearest(swerve));
  }

  public Command getAutonomousCommand() {
    return Commands.print("No autonomous command configured");
  }
}
