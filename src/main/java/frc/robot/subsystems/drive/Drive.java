package frc.robot.subsystems.drive;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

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

  public ChassisVelocities getMeasuredVelocity() {
    return inputs.measuredVelocity;
  }

  public Command stopCommand() {
    return runOnce(this::stop).withName("Stop");
  }

  public Command zeroHeadingCommand() {
    return runOnce(this::zeroHeading).withName("ZeroHeading");
  }

  public Pose2d getPose() {
    return inputs.pose;
  }

  public void resetPose(Pose2d pose) {
    io.resetPose(pose);
  }
}
