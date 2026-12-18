package frc.robot.subsystems.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.VisionConstants;
import frc.robot.subsystems.drive.Drive;
import java.util.List;
import org.littletonrobotics.junction.Logger;

/**
 * Reads AprilTag pose estimates and adds plausible, timestamped measurements to Drive's estimator.
 *
 * <p>PhotonVisionIO performs camera-specific estimation; this class owns policy shared across
 * cameras: logging, field-bound checks, and confidence weighting. No object-detection or game-piece
 * tracking is implemented here. The boolean constructor option currently selects real PhotonVision
 * IO versus a no-op IO; it does not create simulated camera frames.
 */
public class Vision extends SubsystemBase {
  private static final double SINGLE_TAG_STD_DEV_METERS = 0.7;
  private static final double MULTI_TAG_STD_DEV_METERS = 0.25;
  private static final double ANGLE_STD_DEV_RADIANS = 0.5;

  private final Drive drive;
  private final AprilTagFieldLayout fieldLayout;
  private final List<Camera> cameras;

  public Vision(Drive drive, boolean usePhotonCameras) {
    this.drive = drive;
    fieldLayout = AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);
    cameras =
        List.of(
            new Camera(
                "FrontLeft",
                createIO(
                    usePhotonCameras,
                    VisionConstants.FRONT_LEFT_NAME,
                    VisionConstants.FRONT_LEFT_TRANSFORM)),
            new Camera(
                "FrontRight",
                createIO(
                    usePhotonCameras,
                    VisionConstants.FRONT_RIGHT_NAME,
                    VisionConstants.FRONT_RIGHT_TRANSFORM)),
            new Camera(
                "RearLeft",
                createIO(
                    usePhotonCameras,
                    VisionConstants.REAR_LEFT_NAME,
                    VisionConstants.REAR_LEFT_TRANSFORM)),
            new Camera(
                "RearRight",
                createIO(
                    usePhotonCameras,
                    VisionConstants.REAR_RIGHT_NAME,
                    VisionConstants.REAR_RIGHT_TRANSFORM)));
  }

  private VisionIO createIO(boolean usePhotonCameras, String name, Transform3d transform) {
    return usePhotonCameras ? new PhotonVisionIO(name, transform, fieldLayout) : new VisionIO() {};
  }

  @Override
  public void periodic() {
    for (Camera camera : cameras) {
      camera.io.updateInputs(camera.inputs);
      Logger.processInputs("Vision/" + camera.name, camera.inputs);
      if (camera.inputs.hasEstimate && isPlausibleFieldPose(camera.inputs.estimatedPose)) {
        addVisionMeasurement(camera.inputs);
      }
    }
  }

  /**
   * Weight distant and single-tag observations less strongly. Large standard deviations tell the
   * pose estimator to trust wheel/gyro odometry more than that camera measurement. Single-tag yaw
   * is effectively ignored because its rotational ambiguity is usually too large.
   */
  private void addVisionMeasurement(VisionIOInputsAutoLogged inputs) {
    double scale =
        Math.max(1.0, inputs.averageTagDistanceMeters * inputs.averageTagDistanceMeters / 4.0);
    double xyStdDev =
        (inputs.tagCount > 1 ? MULTI_TAG_STD_DEV_METERS : SINGLE_TAG_STD_DEV_METERS) * scale;
    double thetaStdDev = inputs.tagCount > 1 ? ANGLE_STD_DEV_RADIANS * scale : 1.0e6;
    drive.addVisionMeasurement(
        inputs.estimatedPose,
        inputs.timestampSeconds,
        VecBuilder.fill(xyStdDev, xyStdDev, thetaStdDev));
  }

  private boolean isPlausibleFieldPose(Pose2d pose) {
    return pose.getX() >= 0.0
        && pose.getY() >= 0.0
        && pose.getX() <= fieldLayout.getFieldLength()
        && pose.getY() <= fieldLayout.getFieldWidth();
  }

  private static class Camera {
    final String name;
    final VisionIO io;
    final VisionIOInputsAutoLogged inputs = new VisionIOInputsAutoLogged();

    Camera(String name, VisionIO io) {
      this.name = name;
      this.io = io;
    }
  }
}
