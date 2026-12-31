package first.robot.subsystems.drive;

public final class DriveConstants {

    public static final int ID_PIGEON = 22;  //  ATUALIZAR A CADA TEMPORADA
    public static final String CAN_BUS_PIGEON = "";  //  ATUALIZAR A CADA TEMPORAD
  
    private DriveConstants() {}

  public static final double MAX_SPEED_METERS_PER_SECOND = 4.0;

  public static final double MAX_ANGULAR_SPEED_RADIANS_PER_SECOND = 2.0 * Math.PI;

  public static final double JOYSTICK_DEADBAND_PERCENT = 0.05;

  public static final double MODULE_ANGLE_LAG_SECONDS = 0.055;

  public static final double TRANSLATION_KP = 4.0;
  public static final double ROTATION_KP = 3.0;

  public static final double START_X_METERS = 3.0;
  public static final double START_Y_METERS = 3.0;
}
