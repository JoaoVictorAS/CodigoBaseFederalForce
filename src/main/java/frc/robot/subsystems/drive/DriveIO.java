package frc.robot.subsystems.drive;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

public interface DriveIO {

  @AutoLog
  class DriveIOInputs {
    public Pose2d pose = Pose2d.ZERO;

    public ChassisVelocities measuredVelocity = new ChassisVelocities();

    public double gyroYawRadians = 0.0;

    public SwerveModuleVelocity[] moduleStates = new SwerveModuleVelocity[] {};
    public SwerveModuleVelocity[] moduleSetpoints = new SwerveModuleVelocity[] {};

    public double[] driveAppliedVolts = new double[] {};
    public double[] driveCurrentAmps = new double[] {};
    public double[] angleAppliedVolts = new double[] {};
    public double[] angleCurrentAmps = new double[] {};
  }

  default void updateInputs(DriveIOInputs inputs) {}

  default void setFieldVelocity(ChassisVelocities velocity) {}

  default void stop() {}

  default void zeroHeading() {}

  default void resetPose(Pose2d pose) {}
}
