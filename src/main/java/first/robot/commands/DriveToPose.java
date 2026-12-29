package first.robot.commands;

import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile;

import first.robot.subsystems.drive.Drive;

public class DriveToPose extends Command {

    private final Drive swerve;
    private final Supplier<Pose2d> targetSupplier;
    private Pose2d targetPose;
    private boolean onTarget;
    
    private final ProfiledPIDController SpeedPid = new ProfiledPIDController(AlignConstansts.SPEED_KP,0.0,AlignConstansts.SPEED_KD, new TrapezoidProfile.Constraints(AlignConstansts.SPEED_MAX_VEL,AlignConstansts.SPEED_MAX_ACCEL));
    private final ProfiledPIDController HeadingPid = new ProfiledPIDController(AlignConstansts.HEADING_KP, 0.0 , AlignConstansts.HEANDING_KD, new TrapezoidProfile.Constraints(AlignConstansts.HEADING_MAX_VEL, AlignConstansts.HEADING_MAX_ACCEL));

  public DriveToPose(Drive swerve, Supplier<Pose2d> targetSupplier) {
    this.swerve = swerve;
    this.targetSupplier = targetSupplier;
    HeadingPid.enableContinuousInput(-Math.PI, Math.PI);
    addRequirements(swerve);
  }

  
  @Override
  public void initialize() {
    targetPose = targetSupplier.get();
    Pose2d currentPose = swerve.getPose();

    Translation2d toTarget = targetPose.getTranslation().minus(currentPose.getTranslation());
    double distance = toTarget.getNorm();

    ChassisVelocities a = swerve.getRobotRelativeSpeeds().toFieldRelative(currentPose.getRotation());

    double velocityTowardTarget = 0.0;
    if (distance > 0.005) {
        Translation2d direction = toTarget.div(distance);
        velocityTowardTarget = -(a.vx * direction.getX() + a.vy * direction.getY());
    }

    SpeedPid.reset(distance, Math.min(0.0, velocityTowardTarget));
    HeadingPid.reset(currentPose.getRotation().getRadians(), swerve.getRobotRelativeSpeeds().omega);
  }

  @Override
  public void execute() {
    Pose2d currentPose = swerve.getPose();
    Translation2d toTarget = targetPose.getTranslation().minus(currentPose.getTranslation());
    double distance = toTarget.getNorm();

    double ffScalar = (distance - AlignConstansts.FF_RADIUS_MIN) / (AlignConstansts.FF_RADIUS_MAX - AlignConstansts.FF_RADIUS_MIN);
    ffScalar = Math.max(0.0, Math.min(1.0, ffScalar));
    
    double pidOutput = SpeedPid.calculate(distance, 0.0);
    double driveSpeed = -(pidOutput + SpeedPid.getSetpoint().velocity * ffScalar);

    Translation2d velocity = new Translation2d();
    if (distance > 1e-6) {
        velocity = toTarget.div(distance).times(driveSpeed);
    }

    if (distance < AlignConstansts.TOLERANCE_DISTANCE) {
      velocity = new Translation2d();
    }
    
    double headingError = currentPose.getRotation().minus(targetPose.getRotation()).getRadians();
    double omega = HeadingPid.calculate(currentPose.getRotation().getRadians(), targetPose.getRotation().getRadians()) + HeadingPid.getSetpoint().velocity * ffScalar;
    if (Math.abs(headingError) < AlignConstansts.TOLERANCE_ANGLE) {
      omega = 0.0;
    }


    ChassisVelocities targetSpeeds = new ChassisVelocities(velocity.getX(), velocity.getY(), omega).toRobotRelative(currentPose.getRotation());
    swerve.runVelocity(targetSpeeds);

    onTarget = distance < AlignConstansts.TOLERANCE_DISTANCE && Math.abs(headingError) < AlignConstansts.TOLERANCE_ANGLE;

    Logger.recordOutput("Align/Target", targetPose);
    Logger.recordOutput("Align/DistanceError", distance);
    Logger.recordOutput("Align/HeadingError", Math.toDegrees(headingError));
    Logger.recordOutput("Align/AtGoal", onTarget);
  }

  @Override
  public boolean isFinished() {
    // Pose2d currentPose = swerve.getPose();
    // double distance = targetPose.getTranslation().getDistance(currentPose.getTranslation());
    // double angleErro = Math.abs(targetPose.getRotation().minus(currentPose.getRotation()).getRadians());
    
    // return distance < 0.02 && angleErro < Math.toRadians(1.0);
    return false;
  }

  public boolean onTarget() {
    return onTarget;
  }
  
  @Override
  public void end(boolean interrupted) {
    swerve.runVelocity(new ChassisVelocities());
  }

}
