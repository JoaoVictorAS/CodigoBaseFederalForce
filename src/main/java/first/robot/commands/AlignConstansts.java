package first.robot.commands;

import com.pathplanner.lib.path.PathConstraints;

public class AlignConstansts {

    public static final int[] TAGS_TARGET = {1,2,3}; //ATUALIZAR A CADA TEMPORADA

    public static final double HALF_ROBOT = 0.425; // ATUALIZAR A CADA TEMPORADA (bumper X m / 2 )
    public static final double TOLERANCE_ROBOT = 0.20;
    public static final double PRE_TARGET_DISTANCE = 0.60;

    public final static PathConstraints LIMITS = new PathConstraints(2.5, 2.5, Math.PI * 2, Math.PI * 4);
    public final static double SPEED_FINAL_PATHFINdING = 1.0;
    public final static double DISTANCE_SKIP_PATHFINDING = 1.0;

    public static final double SPEED_KP = 3.0, SPEED_KD = 0.0;
    public static final double SPEED_MAX_VEL = 2.0, SPEED_MAX_ACCEL = 3.0;

    public static final double HEADING_KP = 4.0, HEANDING_KD = 0.0;
    public static final double HEADING_MAX_VEL = Math.PI * 2, HEADING_MAX_ACCEL = Math.PI * 4;

    public static final double TOLERANCE_DISTANCE = 0.02; //cm
    public static final double TOLERANCE_ANGLE = Math.toRadians(1.0);
    public static final double FF_RADIUS_MIN = 0.05;
    public static final double FF_RADIUS_MAX = 0.80;




}
