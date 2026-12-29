package first.robot.subsystems.drive;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Volts;

import java.io.File;
import java.util.Arrays;
import java.util.function.ToDoubleFunction;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.system.Filesystem;

import first.robot.config.RobotConfig;
import swervelib.commands2.SwerveParser;
import yams.commands2.config.SwerveDriveConfig;
import yams.commands2.swerve.SwerveDrive;
import yams.core.mechanisms.swerve.SwerveModule;
import yams.core.telemetry.enums.TelemetryVerbosity;

public class DriveIOYagsl implements DriveIO {

  private static final class TuningSubsystem extends SubsystemBase {}

  protected final SwerveDrive swerve;

  public DriveIOYagsl() {
    SwerveDriveConfig config =
        new SwerveDriveConfig()
            .withSubsystem(new TuningSubsystem())
            .withStartingPose(
                new Pose2d(
                    DriveConstants.START_X_METERS, DriveConstants.START_Y_METERS, Rotation2d.ZERO))
            .withTranslationController(new PIDController(DriveConstants.TRANSLATION_KP, 0, 0))
            .withRotationController(new PIDController(DriveConstants.ROTATION_KP, 0, 0))
            .withTelemetry("swerve", TelemetryVerbosity.HIGH);

    File directory =
        new File(
            Filesystem.getDeployDirectory(), RobotConfig.getDriveHardware().configDirectory());
    swerve = SwerveParser.createSwerveDrive(directory, config);
  }

  @Override
  public void updateInputs(DriveIOInputs inputs) {
    swerve.updateTelemetry();

    inputs.pose = swerve.getPose();
    inputs.measuredVelocity = swerve.getRobotRelativeSpeed();
    inputs.gyroYawRadians = swerve.getGyroRotation3d().getZ();

    inputs.moduleStates = swerve.getModuleStates();
    inputs.moduleSetpoints = swerve.getDesiredModuleStates();

    inputs.driveAppliedVolts =
        readModules(module -> module.getDriveMotorController().getVoltage().in(Volts));
    inputs.driveCurrentAmps =
        readModules(module -> module.getDriveMotorController().getStatorCurrent().in(Amps));
    inputs.angleAppliedVolts =
        readModules(module -> module.getAzimuthMotorController().getVoltage().in(Volts));
    inputs.angleCurrentAmps =
        readModules(module -> module.getAzimuthMotorController().getStatorCurrent().in(Amps));
  }

  @Override
  public void setFieldVelocity(ChassisVelocities velocity) {
    swerve.setFieldRelativeChassisSpeeds(velocity);
  }

  @Override
  public void stop() {
    swerve.stop();
  }

  @Override
  public void zeroHeading() {
    swerve.zeroOdometryHeading();
  }

  @Override
  public void resetPose(Pose2d pose) {
    swerve.resetOdometry(pose);
  }

  private double[] readModules(ToDoubleFunction<SwerveModule> reading) {
    return Arrays.stream(swerve.getModules()).mapToDouble(reading).toArray();
  }

  @Override
  public void setRobotVelocity(ChassisVelocities velocity) {
    swerve.setRobotRelativeChassisSpeeds(velocity);
  }

  @Override
  public void addVisionMeasurement(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs) {
    swerve.addVisionMeasurement(pose, timestampSeconds, stdDevs);
  }

  @Override
  public Pose2d getSimPose() {
    return swerve.getSimPose();
  }

}
