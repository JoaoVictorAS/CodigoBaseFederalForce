package first.robot.subsystems.vision;

import java.util.HashSet;
import java.util.LinkedList;
import java.util.List;
import java.util.Set;

import org.photonvision.PhotonCamera;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;

public class VIsionIOPhotonVision implements VisionIO{

    protected final PhotonCamera camera;
    protected final Transform3d robotToCamera;

    public VIsionIOPhotonVision(String name, Transform3d robotToCamera) {
        this.camera = new PhotonCamera(name);
        this.robotToCamera = robotToCamera;
    }

    @Override
    public void updateInputs(VisionIOInputs inputs) {
        inputs.connected = camera.isConnected();

        Set<Short> tagsIds = new HashSet<>();
        List<PoseObservation> poseObservations = new LinkedList<>();

        for (var result : camera.getAllUnreadResults()) {
            if (result.hasTargets()) {
                inputs.latestTargetObservation = new TargetObservation(Rotation2d.fromDegrees(result.getBestTarget().getYaw()), Rotation2d.fromDegrees(result.getBestTarget().getPitch()));
            } else {
                inputs.latestTargetObservation = new TargetObservation(Rotation2d.ZERO, Rotation2d.ZERO);
            }

            if (result.multitagResult.isPresent()) {
                var multitagResult = result.multitagResult.get();
                Transform3d fieldToCamera = multitagResult.estimatedPose.best;

                Transform3d fielToRobot = fieldToCamera.plus(robotToCamera.inverse());
                Pose3d robotPose = new Pose3d(fielToRobot.getTranslation(), fielToRobot.getRotation());

                double totalTagDistance = 0.0;
                for ( var target : result.targets) {
                    totalTagDistance += target.bestCameraToTarget.getTranslation().getNorm();
                }
                tagsIds.addAll(multitagResult.fiducialIDsUsed);

                poseObservations.add(new PoseObservation(result.getTimestampSeconds(), robotPose, multitagResult.estimatedPose.ambiguity, multitagResult.fiducialIDsUsed.size(), totalTagDistance / result.targets.size(), PoseObservationType.PHOTONVISION));  
            } else if (!result.targets.isEmpty()) {
                var target = result.targets.get(0);
                var tagPose = VisionConstants.APRIL_TAG_LAYOUT.getTagPose(target.fiducialId);

                if (tagPose.isPresent()) {
                    Transform3d fieldToTarget = new Transform3d(tagPose.get().getTranslation(), tagPose.get().getRotation());
                    Transform3d cameraToTarget = target.bestCameraToTarget;
                    Transform3d fieldToCamera = fieldToTarget.plus(cameraToTarget.inverse());
                    Transform3d fieldToRobot = fieldToCamera.plus(robotToCamera.inverse());
                    Pose3d robotPose = new Pose3d(fieldToRobot.getTranslation(), fieldToRobot.getRotation());

                    tagsIds.add((short) target.fiducialId);
                    poseObservations.add(new PoseObservation(result.getTimestampSeconds(),robotPose,target.poseAmbiguity,1,cameraToTarget.getTranslation().getNorm(),PoseObservationType.PHOTONVISION));
                }
            }
        }

        inputs.poseObservations = poseObservations.toArray(new PoseObservation[0]);
        inputs.idTags = new int[tagsIds.size()];

        int i = 0;
        for (int id : tagsIds) {
            inputs.idTags[i++] = id;
        }
    }
}
