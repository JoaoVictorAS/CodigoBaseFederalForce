package first.robot.subsystems.drive;

import java.io.File;
import java.util.function.DoubleSupplier;

import org.littletonrobotics.junction.Logger;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.system.Filesystem;

import com.pathplanner.lib.config.RobotConfig;

import swervelib.commands2.SwerveParser;
import yams.commands2.config.SwerveDriveConfig;
import yams.commands2.swerve.SwerveDrive;
import yams.commands2.swerve.SwerveInputStream;
import yams.core.telemetry.enums.TelemetryVerbosity;

public class Drive extends SubsystemBase {

  private final SwerveDrive drive;

  RobotConfig config;

  public Drive() {
    var cfg = new SwerveDriveConfig().withStartingPose(new Pose2d(3, 3, Rotation2d.ZERO))
    .withSubsystem(this)
    .withTranslationController(new PIDController(4, 0, 0))
    .withRotationController(new PIDController(3, 0, 0))
    .withTelemetry("swerve", TelemetryVerbosity.HIGH);

    try {
      drive = SwerveParser.createSwerveDrive(new File(Filesystem.getDeployDirectory(), "swerve"), cfg);
    } catch (Exception e) {
      throw new RuntimeException("Falha ao carregar configuracao do swerve", e);
    }

  }

  public SwerveInputStream getAngularVelocityStream(DoubleSupplier x, DoubleSupplier y,DoubleSupplier rot)
  {
    return SwerveInputStream.of(drive, x, y, rot);
  }

  public Command driveFieldRelative(SwerveInputStream stream)
  {
    return run(() -> drive.setFieldRelativeChassisSpeeds(stream.get())).withName("Drive Field Relative");
  }

  public Command zeroOdometryHeading()
  {
    return Commands.runOnce(drive::zeroOdometryHeading, this).withName("Zero Odometry Heading");
  }

  public Pose2d getPose(){
    return drive.getPose();
  }

  public void resetPose(Pose2d pose){
    drive.resetOdometry(pose);
  }

  public Rotation2d getRotation() { 
    return drive.getRotation(); 
  }

  public Pose2d getSimPose() { 
    return drive.getSimPose(); 
  }

  public void addVisionMeasurement(Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs) {
    drive.addVisionMeasurement(pose, timestamp, stdDevs);
  }

  public ChassisVelocities getRobotRelativeSpeeds() { 
    return drive.getRobotRelativeSpeed(); 
  }

  public void runVelocity(ChassisVelocities speeds) {
    drive.setRobotRelativeChassisSpeeds(speeds);
  }

  @Override
  public void periodic()
  {
    drive.updateTelemetry();

    Logger.recordOutput("Drive/Pose", getPose());

  }

  @Override
  public void simulationPeriodic()
  {
    drive.simIterate();
  }
}