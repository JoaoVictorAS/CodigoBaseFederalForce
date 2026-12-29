package first.robot.subsystems.vision;

import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;

public final class VisionConstants {
  private VisionConstants() {}

  public static final Field APRIL_TAG_LAYOUT = Fields.DEFAULT_FIELD.loadField();

  public static final String LIMELIGHT_01 = "limelight-federal"; //  ATUALIZAR A CADA TEMPORADA
  public static final String LIMELIGHT_02 = "limelight-3G"; //  ATUALIZAR A CADA TEMPORADA

  public static final Transform3d POSE_LIMELIGHT_01_ROBOT = new Transform3d(0.30,0.0,0.25, new Rotation3d(0.0,Math.abs(-20),0.0)); //  ATUALIZAR A CADA TEMPORADA
  public static final Transform3d POSE_LIMELIGHT_02_ROBOT = new Transform3d(0.0,0.0,0.0, new Rotation3d(0.0,0.0,0.0)); //  ATUALIZAR A CADA TEMPORADA

  public static final double MAX_AMBIGUITY = 0.3;
  public static final double MAX_Z_ERROR_METERS = 0.75;

  public static final double LINEAR_STD_DEV_BASELINE_METERS = 0.02;
  public static final double ANGULAR_STD_DEV_BASELINE_RAD = 0.06;

  public static final double[] CAMERA_STD_DEV_FACTORS = new double[] {1.0, 1.0};

  public static final double LINEAR_STD_DEV_MEGATAG2_FACTOR = 0.5;
  public static final double ANGULAR_STD_DEV_MEGATAG2_FACTOR = Double.POSITIVE_INFINITY;

  public static final int PIXEL_WIDTH = 1280;
  public static final int PIXEL_HEIGHT = 800;
  public static final double DIAGONAL_FIELD_OF_VIEW = 91.14;

}


