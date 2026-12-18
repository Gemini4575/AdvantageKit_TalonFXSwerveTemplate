package frc.robot.subsystems.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Transform3d;
import java.util.Optional;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.PhotonPoseEstimator.PoseStrategy;

/**
 * PhotonVision implementation of one camera's input contract.
 *
 * <p>Unread pipeline results are converted to field-relative robot poses using the field tag layout
 * and the camera mount transform. Multi-tag coprocessor solving is preferred; lowest-ambiguity
 * single-tag solving is the fallback. The returned capture timestamp (rather than the current robot
 * loop time) is what allows Drive's estimator to compensate for camera/network latency.
 */
public class PhotonVisionIO implements VisionIO {
  private final PhotonCamera camera;
  private final PhotonPoseEstimator estimator;

  public PhotonVisionIO(
      String cameraName, Transform3d robotToCamera, AprilTagFieldLayout fieldLayout) {
    camera = new PhotonCamera(cameraName);
    estimator =
        new PhotonPoseEstimator(
            fieldLayout, PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR, robotToCamera);
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    inputs.connected = camera.isConnected();
    inputs.hasEstimate = false;
    inputs.tagCount = 0;
    inputs.averageTagDistanceMeters = 0.0;
    inputs.tagIds = new int[] {};

    for (var result : camera.getAllUnreadResults()) {
      Optional<EstimatedRobotPose> estimate = estimator.estimateCoprocMultiTagPose(result);
      if (estimate.isEmpty()) {
        estimate = estimator.estimateLowestAmbiguityPose(result);
      }

      if (estimate.isPresent()) {
        var robotPose = estimate.get();
        inputs.hasEstimate = true;
        inputs.estimatedPose = robotPose.estimatedPose.toPose2d();
        inputs.timestampSeconds = robotPose.timestampSeconds;
        inputs.tagCount = robotPose.targetsUsed.size();
        inputs.averageTagDistanceMeters =
            robotPose.targetsUsed.stream()
                .mapToDouble(target -> target.getBestCameraToTarget().getTranslation().getNorm())
                .average()
                .orElse(0.0);
        inputs.tagIds =
            robotPose.targetsUsed.stream().mapToInt(target -> target.getFiducialId()).toArray();
      }
    }
  }
}
