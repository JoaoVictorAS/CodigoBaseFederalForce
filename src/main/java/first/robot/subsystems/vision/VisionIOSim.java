package first.robot.subsystems.vision;

import java.util.function.Supplier;

import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;

public class VisionIOSim extends VIsionIOPhotonVision{

    private static VisionSystemSim visionSim;

    private final Supplier<Pose2d> poseSupplier;
    private final PhotonCameraSim cameraSim;

    public VisionIOSim(String name, Transform3d robotToCamera, Supplier<Pose2d> poseSupplier) {
        
        super(name,robotToCamera);
        this.poseSupplier = poseSupplier;

        if (visionSim == null) {
            visionSim = new VisionSystemSim("main");
            visionSim.addAprilTags(VisionConstants.APRIL_TAG_LAYOUT);
        }

        var cameraPropertics = new SimCameraProperties();
        cameraPropertics.setCalibration(VisionConstants.PIXEL_WIDTH, VisionConstants.PIXEL_HEIGHT, Rotation2d.fromDegrees(VisionConstants.DIAGONAL_FIELD_OF_VIEW));
        cameraPropertics.setCalibError(0.25, 0.08);
        cameraPropertics.setFPS(45);
        cameraPropertics.setAvgLatencyMs(35);
        cameraPropertics.setLatencyStdDevMs(5);

        cameraSim = new PhotonCameraSim(camera, cameraPropertics, VisionConstants.APRIL_TAG_LAYOUT);

        visionSim.addCamera(cameraSim, robotToCamera);
    }
    
    @Override
    public void updateInputs(VisionIOInputs inputs) {
        visionSim.update(poseSupplier.get());

        super.updateInputs(inputs);
    }

}
