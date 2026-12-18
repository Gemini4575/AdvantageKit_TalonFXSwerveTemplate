// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.RobotBase;

/** Robot-wide settings that affect which implementations are constructed or how sensors are read. */
public final class Constants {
  /** Desktop mode can be changed to REPLAY to run against a previously recorded WPILOG. */
  public static final Mode simMode = Mode.SIM;

  /** A roboRIO always uses real hardware; desktop execution uses the selected desktop mode. */
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;

  public enum Mode {
    /** Running with the physical robot hardware. */
    REAL,

    /** Running the software simulation implementations. */
    SIM,

    /** Reading sensor inputs from a recorded AdvantageKit log. */
    REPLAY
  }

  /**
   * PhotonVision camera identifiers and robot-to-camera transforms.
   *
   * <p>The transform is the camera pose expressed in robot coordinates: +X is forward, +Y is left,
   * and +Z is up. These symmetric values are placeholders. Measure the actual camera poses before
   * using their estimates for localization; transform errors become systematic robot-pose errors.
   */
  public static final class VisionConstants {
    private VisionConstants() {}

    public static final String FRONT_LEFT_NAME = "FrontLeft";
    public static final String FRONT_RIGHT_NAME = "FrontRight";
    public static final String REAR_LEFT_NAME = "RearLeft";
    public static final String REAR_RIGHT_NAME = "RearRight";

    private static Transform3d camera(double xMeters, double yMeters, double yawDegrees) {
      return new Transform3d(
          new Translation3d(xMeters, yMeters, 0.35),
          new Rotation3d(0.0, Math.toRadians(-15.0), Math.toRadians(yawDegrees)));
    }

    public static final Transform3d FRONT_LEFT_TRANSFORM = camera(0.30, 0.27, 45.0);
    public static final Transform3d FRONT_RIGHT_TRANSFORM = camera(0.30, -0.27, -45.0);
    public static final Transform3d REAR_LEFT_TRANSFORM = camera(-0.30, 0.27, 135.0);
    public static final Transform3d REAR_RIGHT_TRANSFORM = camera(-0.30, -0.27, -135.0);
  }
}
