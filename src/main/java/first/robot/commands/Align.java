package first.robot.commands;

import java.util.ArrayList;
import java.util.List;
import java.util.Set;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;

import com.pathplanner.lib.auto.AutoBuilder;

import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.vision.VisionConstants;

public class Align {

    private Align() {}

    private final static List<Pose2d> TARGETS = createTargets();

    private static List<Pose2d> createTargets() {
        List<Pose2d> targets = new ArrayList<>();
        double distance = AlignConstansts.HALF_ROBOT + AlignConstansts.TOLERANCE_ROBOT;
        Transform2d offset = new Transform2d(distance, 0.0, Rotation2d.fromDegrees(180));
        
        for(int id : AlignConstansts.TAGS_TARGET) {
            VisionConstants.APRIL_TAG_LAYOUT.getTagPose(id).ifPresentOrElse(tagPose -> targets.add(tagPose.toPose2d().transformBy(offset)), () -> DriverStationErrors.reportWarning("Align: tag " + id + " nao existe no campo", false));
        }
        return targets;
    }

    public static Pose2d NearestTarget(Drive drive) {
        return drive.getPose().nearest(TARGETS);
    }

    private static Pose2d preTarget(Pose2d target) {
        return target.transformBy(new Transform2d(-AlignConstansts.PRE_TARGET_DISTANCE, 0.0, Rotation2d.ZERO));
    }

    public static Command align(Drive drive, Pose2d target) {
        double distance = drive.getPose().getTranslation().getDistance(target.getTranslation());

        if (distance < AlignConstansts.DISTANCE_SKIP_PATHFINDING) {
            return new DriveToPose(drive, () -> target);
        }

        return Commands.sequence(AutoBuilder.pathfindToPose(preTarget(target), AlignConstansts.LIMITS, AlignConstansts.SPEED_FINAL_PATHFINdING),new DriveToPose(drive, () -> target));
    }

    public static Command alignToNearest(Drive drive) {
        return Commands.defer(() -> {
        if (TARGETS.isEmpty()) {
            return Commands.none();
        }
        return align(drive, NearestTarget(drive));
        }, Set.of(drive));
    }

}

