package frc.robot.subsystems.vision;

import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleSupplier;

import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.networktables.StructArrayPublisher;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;
import org.wpilib.command2.SubsystemBase;
import frc.robot.Robot;
import frc.robot.constants.subsystems.VisionConstants;
import frc.robot.subsystems.vision.VisionCamera.PoseObservation;
import frc.robot.subsystems.vision.VisionCamera.PoseType;

public class Vision extends SubsystemBase {
    @FunctionalInterface
    public interface VisionConsumer {
        void accept(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs);
    }

    public enum Verdict {
        ACCEPTED,
        NO_TAGS,
        OUTSIDE_FIELD,
        TOO_AMBIGUOUS,
        TOO_FAR,
        SPINNING_TOO_FAST
    }

    private final VisionConsumer consumer;
    private final DoubleSupplier yawRateRotPerSec;
    private final List<VisionCamera> cameras;

    private final List<Alert> disconnectedAlerts = new ArrayList<>();
    private final List<StructArrayPublisher<Pose2d>> acceptedPublishers = new ArrayList<>();
    private final List<StructArrayPublisher<Pose2d>> rejectedPublishers = new ArrayList<>();
    private final List<StringPublisher> verdictPublishers = new ArrayList<>();

    // private VisionSystemSim visionSim;

    public Vision(VisionConsumer consumer, DoubleSupplier yawRateRotPerSec, VisionCamera... cameras) {
        this.consumer = consumer;
        this.yawRateRotPerSec = yawRateRotPerSec;
        this.cameras = List.of(cameras);

        NetworkTable table = NetworkTableInstance.getDefault().getTable("Vision");
        for (VisionCamera camera : this.cameras) {
            String name = camera.getName();
            disconnectedAlerts.add(new Alert("VisionCameraDisconnected/" + camera,
                    "Vision camera '" + camera + "' is disconnected", Level.MEDIUM));
            acceptedPublishers.add(table.getStructArrayTopic(name + "/AcceptedPoses", Pose2d.struct).publish());
            rejectedPublishers.add(table.getStructArrayTopic(name + "/RejectedPoses", Pose2d.struct).publish());
            verdictPublishers.add(table.getStringTopic(name + "/LastVerdict").publish());
        }

        // if (Robot.isSimulation()) {
        // visionSim = new VisionSystemSim("main");
        // visionSim.addAprilTags(VisionConstants.TAG_LAYOUT);
        // for (VisionCamera camera : this.cameras) {
        // camera.addToSimulation(visionSim);
        // }
        // }
    }

    public void updateSimulation(Pose2d truePose) {
        // if (Robot.isSimulation()) {
        // if (visionSim != null) {
        // visionSim.update(truePose);
        // }
        // }
    }

    @Override
    public void periodic() {
        double yawRate = yawRateRotPerSec.getAsDouble();

        for (int i = 0; i < cameras.size(); i++) {
            VisionCamera camera = cameras.get(i);

            disconnectedAlerts.get(i).set(!camera.isConnected());

            List<Pose2d> accepted = new ArrayList<>();
            List<Pose2d> rejected = new ArrayList<>();

            for (PoseObservation observation : camera.update()) {
                Verdict verdict = checkObservation(observation, yawRate);
                verdictPublishers.get(i).set(verdict.name());

                if (verdict != Verdict.ACCEPTED) {
                    rejected.add(observation.pose());
                    continue;
                }

                accepted.add(observation.pose());
                consumer.accept(observation.pose(), observation.timestamp(),
                        computeStdDevs(observation, camera.getTrustFactor()));
            }

            rejectedPublishers.get(i).set(rejected.toArray(new Pose2d[0]));
            acceptedPublishers.get(i).set(accepted.toArray(new Pose2d[0]));
        }
    }

    /**
     * Decides whether an observation is good enough to use at all.
     *
     * @param observation      what a camera saw
     * @param yawRateRotPerSec how fast the robot is spinning right now (rot/s)
     * @return ACCEPTED, or the reason it was rejected
     */
    static Verdict checkObservation(PoseObservation observation, double yawRateRotPerSec) {
        // No tag
        if (observation.tagCount() == 0) {
            return Verdict.NO_TAGS;
        }

        // Outside the field
        Pose2d pose = observation.pose();
        double fieldLength = VisionConstants.TAG_LAYOUT.getFieldLength();
        double fieldWidth = VisionConstants.TAG_LAYOUT.getFieldWidth();
        if (pose.getX() < 0.0 || pose.getX() > fieldLength || pose.getY() < 0.0 || pose.getY() > fieldWidth) {
            return Verdict.OUTSIDE_FIELD;
        }

        // Too ambiguous
        if (observation.type() == PoseType.PHOTON_SINGLE_TAG
                && observation.ambiguity() > VisionConstants.MAX_AMBIGUITY) {
            return Verdict.TOO_AMBIGUOUS;
        }

        // Too far
        if (observation.tagCount() == 1
                && observation.averageTagDistance() > VisionConstants.MAX_SINGLE_TAG_DISTANCE_METERS) {
            return Verdict.TOO_FAR;
        }

        // Spinning too fast
        if (observation.type() == PoseType.MEGA_TAG_2 && yawRateRotPerSec > VisionConstants.MAX_YAW_RATE_ROT_PER_SEC) {
            return Verdict.SPINNING_TOO_FAST;
        }

        return Verdict.ACCEPTED;
    }

    /**
     * Decides how much to trust an accepted observation.
     * Smaller numbers = more trust. Returned as [x, y, heading].
     * 
     * @param observation what a camera saw
     * @param trustFactor the trust factor for that camera
     * @return the computed standard deviation
     */
    static Matrix<N3, N1> computeStdDevs(PoseObservation observation, double trustFactor) {
        double distance = Math.max(observation.averageTagDistance(), VisionConstants.MIN_TAG_DISTANCE_METERS);
        double factor = (distance * distance) / observation.tagCount() * trustFactor;
        double linearStdDev = factor * VisionConstants.LINEAR_STD_DEV_BASELINE_METERS;
        double angularStdDev = factor * VisionConstants.ANGULAR_STD_DEV_BASELINE_RADIANS;

        if (observation.type() == PoseType.MEGA_TAG_2) {
            linearStdDev *= VisionConstants.MEGATAG2_LINEAR_FACTOR;
            angularStdDev = VisionConstants.IGNORE_STD_DEV;
        }

        return VecBuilder.fill(linearStdDev, linearStdDev, angularStdDev);
    }
}