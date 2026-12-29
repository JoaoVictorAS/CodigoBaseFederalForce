package first.robot.subsystems.vision;

import java.util.LinkedList;
import java.util.List;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

import first.robot.subsystems.vision.VisionIO.PoseObservationType;

public class Vision extends SubsystemBase{

    private final VisionConsumer consumer;
    private final VisionIO[] io;
    private final VisionIOInputsAutoLogged[] inputs;
    private final Alert[] disconnectedAlerts;


    @FunctionalInterface
    public static interface VisionConsumer {
        void accept(Pose2d visionRobotPoseMeters, double timestampSeconds, Matrix<N3,N1> visionMeasurementStdDevs);
    }

    public Vision(VisionConsumer consumer, VisionIO... io) {
        this.consumer = consumer;
        this.io = io;

        this.inputs = new VisionIOInputsAutoLogged[io.length];
        for(int i = 0; i < inputs.length; i++) {
            inputs[i] = new VisionIOInputsAutoLogged();
        }

        this.disconnectedAlerts = new Alert[io.length];
        for (int i = 0; i < inputs.length; i++) {
            disconnectedAlerts[i] = new Alert("VisionCamera " + Integer.toString(i), "Vision camera " + Integer.toString(i) + " is disconnected", Level.MEDIUM);
        }
    }

    public Rotation2d getTargetX(int cameraIndex) { 
        return inputs[cameraIndex].latestTargetObservation.tx(); 
    }

    @Override
    public void periodic() {
        for(int i = 0; i < io.length; i++) {
            io[i].updateInputs(inputs[i]);
            Logger.processInputs("Vision/Camera" + Integer.toString(i), inputs[i]);
        }

        List<Pose3d> allTagPoses = new LinkedList<>();
        List<Pose3d> allRobotPoses = new LinkedList<>();
        List<Pose3d> allRobotPosesAccepted = new LinkedList<>();
        List<Pose3d> allRobotPosesRejected = new LinkedList<>();

        for (int cameraIndex = 0; cameraIndex < io.length; cameraIndex++) {
            disconnectedAlerts[cameraIndex].set(!inputs[cameraIndex].connected);

            List<Pose3d> tagPoses = new LinkedList<>();
            List<Pose3d> robotPoses = new LinkedList<>();
            List<Pose3d> robotPosesAccepted = new LinkedList<>();
            List<Pose3d> robotPosesRejected = new LinkedList<>();

            for (int tagId : inputs[cameraIndex].idTags) {
                var tagPose = VisionConstants.APRIL_TAG_LAYOUT.getTagPose(tagId);
                if (tagPose.isPresent()) {
                    tagPoses.add(tagPose.get());
                }
            }

            for(var observation : inputs[cameraIndex].poseObservations) {
                boolean rejectPose =observation.tagCount() == 0 || (observation.tagCount() == 1 && observation.ambiguity() > VisionConstants.MAX_AMBIGUITY)|| Math.abs(observation.pose().getZ()) > VisionConstants.MAX_Z_ERROR_METERS|| observation.pose().getX() < 0.0|| observation.pose().getX() > VisionConstants.APRIL_TAG_LAYOUT.getFieldLength()|| observation.pose().getY() < 0.0|| observation.pose().getY() > VisionConstants.APRIL_TAG_LAYOUT.getFieldWidth();
                robotPoses.add(observation.pose());

                if (rejectPose) {
                    robotPosesRejected.add(observation.pose());
                    continue;
                } else {
                    robotPosesAccepted.add(observation.pose());
                }

                double stdDevFactor = Math.pow(observation.averageTagDistance(), 2.0) / observation.tagCount();
                double linearStdDev = VisionConstants.LINEAR_STD_DEV_BASELINE_METERS * stdDevFactor;
                double angularStdDev = VisionConstants.ANGULAR_STD_DEV_BASELINE_RAD * stdDevFactor;

                if (observation.type() == PoseObservationType.MEGATAG_2) {
                    linearStdDev *= VisionConstants.LINEAR_STD_DEV_MEGATAG2_FACTOR;
                    angularStdDev *= VisionConstants.ANGULAR_STD_DEV_MEGATAG2_FACTOR;
                }
                if (cameraIndex < VisionConstants.CAMERA_STD_DEV_FACTORS.length) {
                    linearStdDev *= VisionConstants.CAMERA_STD_DEV_FACTORS[cameraIndex];
                    angularStdDev *= VisionConstants.CAMERA_STD_DEV_FACTORS[cameraIndex];
                }

                consumer.accept(observation.pose().toPose2d(), observation.timestamp(),
                VecBuilder.fill(linearStdDev, linearStdDev, angularStdDev));
            }
            
            Logger.recordOutput("Vision/Camera" + Integer.toString(cameraIndex) + "/TagPoses", tagPoses.toArray(new Pose3d[0]));
            Logger.recordOutput("Vision/Camera" + Integer.toString(cameraIndex) + "/RobotPoses", robotPoses.toArray(new Pose3d[0]));
            Logger.recordOutput("Vision/Camera" + Integer.toString(cameraIndex) + "/RobotPosesAccepted", robotPosesAccepted.toArray(new Pose3d[0]));
            Logger.recordOutput("Vision/Camera" + Integer.toString(cameraIndex) + "/RobotPosesRejected", robotPosesRejected.toArray(new Pose3d[0]));

            allTagPoses.addAll(tagPoses);
            allRobotPoses.addAll(robotPoses);
            allRobotPosesAccepted.addAll(robotPosesAccepted);
            allRobotPosesRejected.addAll(robotPosesRejected);
        }
        
        Logger.recordOutput("Vision/Summary/TagPoses", allTagPoses.toArray(new Pose3d[0]));
        Logger.recordOutput("Vision/Summary/RobotPoses", allRobotPoses.toArray(new Pose3d[0]));
        Logger.recordOutput("Vision/Summary/RobotPosesAccepted", allRobotPosesAccepted.toArray(new Pose3d[0]));
        Logger.recordOutput("Vision/Summary/RobotPosesRejected", allRobotPosesRejected.toArray(new Pose3d[0]));
    
    }
}
