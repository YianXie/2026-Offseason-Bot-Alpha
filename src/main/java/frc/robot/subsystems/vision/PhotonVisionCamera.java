// package frc.robot.subsystems.vision;

// import java.util.ArrayList;
// import java.util.List;
// import java.util.Optional;

// import org.photonvision.EstimatedRobotPose;
// import org.photonvision.PhotonCamera;
// import org.photonvision.PhotonPoseEstimator;
// import org.photonvision.simulation.PhotonCameraSim;
// import org.photonvision.simulation.SimCameraProperties;
// import org.photonvision.simulation.VisionSystemSim;
// import org.photonvision.targeting.PhotonPipelineResult;
// import org.photonvision.targeting.PhotonTrackedTarget;

// import org.wpilib.vision.apriltag.AprilTagFieldLayout;
// import org.wpilib.math.geometry.Rotation2d;
// import org.wpilib.math.geometry.Transform3d;
// import frc.robot.constants.subsystems.VisionConstants;

// public class PhotonVisionCamera extends VisionCamera {
// private final PhotonCamera camera;
// private final PhotonPoseEstimator estimator;

// public PhotonVisionCamera(String name, Transform3d offset,
// AprilTagFieldLayout layout, double trustFactor) {
// super(name, offset, layout, trustFactor);
// camera = new PhotonCamera(name);
// estimator = new PhotonPoseEstimator(layout, offset);
// }

// public PhotonVisionCamera(String name, Transform3d offset, double
// trustFactor) {
// this(name, offset, VisionConstants.TAG_LAYOUT, trustFactor);
// }

// @Override
// public void addToSimulation(VisionSystemSim sim) {
// SimCameraProperties properties = new SimCameraProperties();
// properties.setCalibration(960, 720, Rotation2d.fromDegrees(90));
// properties.setCalibError(0.35, 0.10);
// properties.setFPS(15);
// properties.setAvgLatencyMs(50);
// properties.setLatencyStdDevMs(15);

// PhotonCameraSim cameraSim = new PhotonCameraSim(camera, properties,
// getTagLayout());
// cameraSim.enableDrawWireframe(true);
// sim.addCamera(cameraSim, getOffset());
// }

// @Override
// public List<PoseObservation> update() {
// List<PoseObservation> poseObservations = new ArrayList<>();
// List<PhotonPipelineResult> cameraResults = camera.getAllUnreadResults();
// for (PhotonPipelineResult cameraResult : cameraResults) {
// Optional<EstimatedRobotPose> estimate =
// estimator.estimateCoprocMultiTagPose(cameraResult);
// PoseType type = PoseType.PHOTON_MULTI_TAG;

// if (estimate.isEmpty()) {
// type = PoseType.PHOTON_SINGLE_TAG;
// estimate = estimator.estimateLowestAmbiguityPose(cameraResult);
// }

// if (estimate.isEmpty() || estimate.get().targetsUsed.isEmpty()) {
// continue;
// }

// EstimatedRobotPose estimatedPose = estimate.get();
// List<PhotonTrackedTarget> targets = estimatedPose.targetsUsed;

// double totalDistance = 0.0;
// for (PhotonTrackedTarget target : targets) {
// totalDistance += target.getBestCameraToTarget().getTranslation().getNorm();
// }

// poseObservations.add(new PoseObservation(
// estimatedPose.estimatedPose.toPose2d(),
// estimatedPose.timestampSeconds,
// targets.size(),
// totalDistance / targets.size(),
// targets.get(0).getPoseAmbiguity(),
// type));
// }
// return poseObservations;
// }

// @Override
// public boolean isConnected() {
// return camera.isConnected();
// }
// }