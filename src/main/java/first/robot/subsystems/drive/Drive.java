package first.robot.subsystems.drive;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

public class Drive extends SubsystemBase {

  private final DriveIO io;
  private final DriveIOInputsAutoLogged inputs = new DriveIOInputsAutoLogged();

  public Drive(DriveIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Drive", inputs);
  }

  public void driveFieldRelative(ChassisVelocities velocity) {
    Logger.recordOutput("Drive/FieldVelocitySetpoint", velocity);
    io.setFieldVelocity(velocity);
  }

  public void stop() {
    io.stop();
  }

  public void zeroHeading() {
    io.zeroHeading();
  }

  public ChassisVelocities getRobotRelativeSpeeds() {
    return inputs.measuredVelocity;
  }

  public Command stopCommand() {
    return runOnce(this::stop).withName("Stop");
  }

  public Command zeroOdometryHeading() {
    return runOnce(this::zeroHeading).withName("ZeroHeading");
  }

  public Pose2d getPose() {
    return inputs.pose;
  }

  public void runVelocity(ChassisVelocities velocity) {
    Logger.recordOutput("Drive/RobotVelocitySetpoint", velocity);
    io.setRobotVelocity(velocity);
  }

  public void addVisionMeasurement(Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs) {
    io.addVisionMeasurement(pose, timestamp, stdDevs);
  }

  public Rotation2d getRotation() { 
    return inputs.pose.getRotation(); 
  }

  public Pose2d getSimPose() { 
    return io.getSimPose(); 
  }

  public void resetPose(Pose2d pose) {
    io.resetPose(pose);
  }
}