package first.robot.subsystems.drive;

public class DriveIOSim extends DriveIOYagsl {

  @Override
  public void updateInputs(DriveIOInputs inputs) {
    super.updateInputs(inputs);
    swerve.simIterate();
  }
}
