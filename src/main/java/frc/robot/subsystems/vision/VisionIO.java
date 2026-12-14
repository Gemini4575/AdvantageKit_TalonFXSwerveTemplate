package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Pose2d;
import org.littletonrobotics.junction.AutoLog;

/** Hardware abstraction for a single AprilTag vision camera. */
public interface VisionIO {
  @AutoLog
  class VisionIOInputs {
    public boolean connected = false;
    public boolean hasEstimate = false;
    public Pose2d estimatedPose = Pose2d.kZero;
    public double timestampSeconds = 0.0;
    public int tagCount = 0;
    public double averageTagDistanceMeters = 0.0;
    public int[] tagIds = new int[] {};
  }

  default void updateInputs(VisionIOInputs inputs) {}
}
