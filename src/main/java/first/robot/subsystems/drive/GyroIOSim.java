package first.robot.subsystems.drive;

import java.util.function.Supplier;

import org.wpilib.math.geometry.Rotation2d;

import first.robot.Constants;


public class GyroIOSim implements GyroIO{

    private final Supplier<Rotation2d> rotationSupplier;

    private Rotation2d lastYaw;

    public GyroIOSim(Supplier<Rotation2d> rotationSupplier) {
        this.rotationSupplier = rotationSupplier;
    }

    @Override
    public void updateInputs(GyroIOInputs inputs) {
        inputs.connected = true;

        inputs.yawPosition = rotationSupplier.get();

        if (lastYaw == null) lastYaw = inputs.yawPosition;

        inputs.yawVelocityRadPerSec= inputs.yawPosition.minus(lastYaw).getRadians() / Constants.loopPeriodSecs;
        lastYaw = inputs.yawPosition;
    }
}

