package first.robot.subsystems.vision;

import java.util.HashSet;
import java.util.LinkedList;
import java.util.List;
import java.util.Set;
import java.util.function.Supplier;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.util.Units;
import org.wpilib.networktables.DoubleArrayPublisher;
import org.wpilib.networktables.DoubleArraySubscriber;
import org.wpilib.networktables.DoubleSubscriber;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.system.RobotController;

public class VisionIOLimelight implements VisionIO{

    private final Supplier<Rotation2d> rotationSupplier;
    private final DoubleArrayPublisher orientationPublisher;

    private final DoubleSubscriber latencySubscriber; //tl
    private final DoubleSubscriber txSubscriber;
    private final DoubleSubscriber tySubscriber;
    private final DoubleArraySubscriber megatag1Subscriber;
    private final DoubleArraySubscriber megatag2Subscriber;
    
    public VisionIOLimelight(String name, Supplier<Rotation2d> rotationSupplier) {
        
        var table = NetworkTableInstance.getDefault().getTable(name);
        this.rotationSupplier = rotationSupplier;

        orientationPublisher = table.getDoubleArrayTopic("robot_orientation_set").publish();
        latencySubscriber = table.getDoubleTopic("tl").subscribe(0.0);
        txSubscriber = table.getDoubleTopic("tx").subscribe(0.0);
        tySubscriber = table.getDoubleTopic("ty").subscribe(0.0);

        megatag1Subscriber = table.getDoubleArrayTopic("botpose_wpiblue").subscribe(new double[] {});
        megatag2Subscriber = table.getDoubleArrayTopic("botpose_orb_wpiblue").subscribe(new double[] {});
    }

    @Override
    public void updateInputs(VisionIOInputs inputs) {
        inputs.connected = ((RobotController.getMonotonicTime() - latencySubscriber.getLastChange()) / 1000) < 250;

        inputs.latestTargetObservation = new TargetObservation(Rotation2d.fromDegrees(txSubscriber.get()), Rotation2d.fromDegrees(tySubscriber.get()));

        orientationPublisher.accept(new double[] {rotationSupplier.get().getDegrees(),0.0,0.0,0.0,0.0,0.0});
        
        NetworkTableInstance.getDefault().flush();

        Set<Integer> tagIds = new HashSet<>();
        List<PoseObservation> poseObservations = new LinkedList<>();

        for(var rawSample : megatag1Subscriber.readQueue()) {
            if (rawSample.value.length == 0) continue;
        
            for (int i = 11; i < rawSample.value.length; i += 7) {
                tagIds.add((int) rawSample.value[i]);
            }

            poseObservations.add(new PoseObservation(rawSample.timestamp * 1.0e-6 - rawSample.value[6] * 1.0e-3, parsePose(rawSample.value), rawSample.value.length >= 18 ? rawSample.value[17] : 0.0, (int) rawSample.value[7], rawSample.value[9], PoseObservationType.MEGATAG_1));
        }

        for(var rawSample : megatag2Subscriber.readQueue()) {
            if (rawSample.value.length == 0) continue;
            for (int i = 11; i < rawSample.value.length; i += 7) {
                tagIds.add((int) rawSample.value[i]);
            }

            poseObservations.add(new PoseObservation(rawSample.timestamp * 1.0e-6 - rawSample.value[6] * 1.0e-3, parsePose(rawSample.value), 0.0, (int) rawSample.value[7], rawSample.value[9], PoseObservationType.MEGATAG_2));

        }

        inputs.poseObservations = poseObservations.toArray(new PoseObservation[0]);

        inputs.idTags = new int[tagIds.size()];
       
        int i = 0;
        for (int id : tagIds) {
            inputs.idTags[i++] = id;
        }
    }

    private static Pose3d parsePose(double[] rawLLArray ) {
        return new Pose3d(
        rawLLArray[0], // x 
        rawLLArray[1], // y 
        rawLLArray[2], // z 
        new Rotation3d(
            Units.degreesToRadians(rawLLArray[3]), // roll
            Units.degreesToRadians(rawLLArray[4]), // pitch
            Units.degreesToRadians(rawLLArray[5]))); // yaw
    }
}
