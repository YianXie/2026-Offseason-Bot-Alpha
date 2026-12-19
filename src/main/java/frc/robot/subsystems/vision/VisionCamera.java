package frc.robot.subsystems.vision;

import java.util.List;

// import org.photonvision.simulation.VisionSystemSim;

import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Transform3d;

public abstract class VisionCamera {
    /**
     * name of the camera
     */
    private final String name;

    /**
     * robot-to-camera offset of the camera
     */
    private final Transform3d offset;

    /**
     * the AprilTag layout on the field
     */
    private final Field tagLayout;

    /**
     * The trust factor multiplies the standard deviation (smaller = more trust)
     */
    private final double trustFactor;

    /**
     * PoseType enum
     */
    public enum PoseType {
        /**
         * PhotonVision single tag
         */
        PHOTON_SINGLE_TAG,

        /**
         * PhotonVision multi tag
         */
        PHOTON_MULTI_TAG,

        /**
         * MegaTag2 (Limelight)
         */
        MEGA_TAG_2
    }

    /**
     * PoseObservation record
     * 
     * @param pose               the estimated pose
     * @param timestamp          the FPGA timestamp
     * @param tagCount           the number of tags in view
     * @param averageTagDistance the average distance in meters
     * @param ambiguity          the ambiguity level for single-tag, in the range
     *                           [0, 1], higher means more ambiguous
     * @param type               the type of pose estimation
     */
    public record PoseObservation(
            Pose2d pose, double timestamp, int tagCount, double averageTagDistance, double ambiguity, PoseType type) {
    }

    /**
     * Constructor
     * 
     * @param name        name of the camera
     * @param offset      robot-to-camera offset
     * @param layout      the apriltag layout
     * @param trustFactor a multiplier for how much we should trust this camera
     *                    (smaller = more trust)
     */
    public VisionCamera(String name, Transform3d offset, Field layout, double trustFactor) {
        this.name = name;
        this.offset = offset;
        this.tagLayout = layout;
        this.trustFactor = trustFactor;
    }

    /**
     * Register this camera with the vision simulator. Default: no simulation
     * support
     * 
     * @param sim the PhotonVision simulation system
     */
    // public void addToSimulation(VisionSystemSim sim) {
    // };

    /**
     * Get the camera name
     * 
     * @return the camera name
     */
    public String getName() {
        return name;
    }

    /**
     * Get the camera robot-to-camera offset
     * 
     * @return the robot-to-camera offset
     */
    public Transform3d getOffset() {
        return offset;
    }

    /**
     * Get the field AprilTag layout
     * 
     * @return the field AprilTag layout
     */
    public Field getTagLayout() {
        return tagLayout;
    }

    /**
     * Get the camera's trust factor
     * 
     * @return the camera's trust factor (smaller = more trust)
     */
    public double getTrustFactor() {
        return trustFactor;
    }

    /**
     * Update the camera pose estimation
     * 
     * @return a list of pose observations since the last update
     */
    public abstract List<PoseObservation> update();

    /**
     * Whether the camera can be reached and is active
     * 
     * @return true if the camera is connected, false otherwise
     */
    public abstract boolean isConnected();
}
