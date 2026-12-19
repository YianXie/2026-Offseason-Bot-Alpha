package frc.robot.subsystems.vision;

import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleSupplier;

import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.util.Units;
import frc.robot.LimelightHelpers;
import frc.robot.constants.subsystems.VisionConstants;

public class LimelightCamera extends VisionCamera {
    private final DoubleSupplier yawDegrees;
    private double lastTimestamp;
    private double lastHeartbeat = -1;
    private int loopCounter = 0;
    private boolean isConnected = false;

    public LimelightCamera(String name, Transform3d offset, Field layout, DoubleSupplier getYaw,
            double trustFactor) {
        super(name, offset, layout, trustFactor);
        this.yawDegrees = getYaw;

        Transform3d o = offset;
        LimelightHelpers.setCameraPose_RobotSpace(name, o.getX(), o.getY(), o.getZ(),
                Units.radiansToDegrees(o.getRotation().getX()), Units.radiansToDegrees(o.getRotation().getY()),
                Units.radiansToDegrees(o.getRotation().getZ()));
    }

    public LimelightCamera(String name, Transform3d offset, DoubleSupplier yawDegrees, double trustFactor) {
        this(name, offset, VisionConstants.TAG_LAYOUT, yawDegrees, trustFactor);
    }

    @Override
    public List<PoseObservation> update() {
        double currentHeartbeat = LimelightHelpers.getHeartbeat(super.getName());
        if (loopCounter++ >= 10) {
            isConnected = (currentHeartbeat != lastHeartbeat);
            lastHeartbeat = currentHeartbeat;
            loopCounter = 0;
        }

        List<PoseObservation> observations = new ArrayList<>();

        LimelightHelpers.SetRobotOrientation(super.getName(), yawDegrees.getAsDouble(), 0, 0, 0, 0, 0);
        var estimate = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(super.getName());

        if (estimate == null || estimate.timestampSeconds == lastTimestamp || estimate.tagCount == 0) {
            return observations;
        }

        lastTimestamp = estimate.timestampSeconds;
        if (estimate != null && estimate.tagCount > 0) {
            observations.add(new PoseObservation(
                    estimate.pose,
                    estimate.timestampSeconds,
                    estimate.tagCount,
                    estimate.avgTagDist,
                    estimate.rawFiducials.length > 0 ? estimate.rawFiducials[0].ambiguity : 0.0,
                    PoseType.MEGA_TAG_2));
        }

        return observations;
    }

    @Override
    public boolean isConnected() {
        return isConnected;
    }
}