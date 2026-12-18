// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.*;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.pathfinding.Pathfinding;
import com.pathplanner.lib.util.PathPlannerLogging;
import edu.wpi.first.hal.FRCNetComm.tInstances;
import edu.wpi.first.hal.FRCNetComm.tResourceType;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants;
import frc.robot.Constants.Mode;
import frc.robot.generated.TunerConstants;
import frc.robot.util.LocalADStarAK;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

/**
 * Robot-level swerve subsystem: converts chassis requests to module requests and estimates field pose.
 *
 * <p>Control flows from {@code DriveCommands} or PathPlanner to {@link #runVelocity(ChassisSpeeds)},
 * through WPILib kinematics, then to each {@link Module}. Measurements flow back through the IO
 * snapshots and timestamped odometry arrays, into the pose estimator. Vision later contributes
 * delayed timestamped pose observations through {@link #addVisionMeasurement}.
 */
public class Drive extends SubsystemBase {
  // TunerConstants doesn't include these constants, so they are declared locally
  static final double ODOMETRY_FREQUENCY = TunerConstants.kCANBus.isNetworkFD() ? 250.0 : 100.0;
  public static final double DRIVE_BASE_RADIUS =
      Math.max(
          Math.max(
              Math.hypot(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
              Math.hypot(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY)),
          Math.max(
              Math.hypot(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
              Math.hypot(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY)));

  // PathPlanner config constants
  private static final double ROBOT_MASS_KG = 74.088;
  private static final double ROBOT_MOI = 6.883;
  private static final double WHEEL_COF = 1.2;
  private static final double TEST_TARGET_METERS_PER_SEC = 1.0;
  private static final double TEST_VELOCITY_TOLERANCE_METERS_PER_SEC = 0.25;
  private static final double TEST_TURN_DELTA_ROT = 0.25;
  private static final double TEST_TURN_MIN_MOVEMENT_ROT = 0.08;
  private static final double TEST_TURN_TOLERANCE_ROT = 0.06;
  private static final RobotConfig PP_CONFIG =
      new RobotConfig(
          ROBOT_MASS_KG,
          ROBOT_MOI,
          new ModuleConfig(
              TunerConstants.FrontLeft.WheelRadius,
              TunerConstants.kSpeedAt12Volts.in(MetersPerSecond),
              WHEEL_COF,
              DCMotor.getNEO(1).withReduction(TunerConstants.FrontLeft.DriveMotorGearRatio),
              TunerConstants.FrontLeft.SlipCurrent,
              1),
          getModuleTranslations());

  static final Lock odometryLock = new ReentrantLock();
  private final GyroIO gyroIO;
  private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
  private final Module[] modules = new Module[4]; // FL, FR, BL, BR
  private final SysIdRoutine sysId;
  private final Alert gyroDisconnectedAlert =
      new Alert("Disconnected gyro, using kinematics as fallback.", AlertType.kError);

  private SwerveDriveKinematics kinematics = new SwerveDriveKinematics(getModuleTranslations());
  private Rotation2d rawGyroRotation = Rotation2d.kZero;
  private SwerveModulePosition[] lastModulePositions = // For delta tracking
      new SwerveModulePosition[] {
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition()
      };
  private SwerveDrivePoseEstimator poseEstimator =
      new SwerveDrivePoseEstimator(kinematics, rawGyroRotation, lastModulePositions, Pose2d.kZero);
  private final Rotation2d[] turnTestStartAngles = new Rotation2d[4];
  private final Rotation2d[] turnTestTargetAngles = new Rotation2d[4];

  public Drive(
      GyroIO gyroIO,
      ModuleIO flModuleIO,
      ModuleIO frModuleIO,
      ModuleIO blModuleIO,
      ModuleIO brModuleIO) {
    this.gyroIO = gyroIO;
    modules[0] = new Module(flModuleIO, 0, TunerConstants.FrontLeft);
    modules[1] = new Module(frModuleIO, 1, TunerConstants.FrontRight);
    modules[2] = new Module(blModuleIO, 2, TunerConstants.BackLeft);
    modules[3] = new Module(brModuleIO, 3, TunerConstants.BackRight);

    // Usage reporting for swerve template
    HAL.report(tResourceType.kResourceType_RobotDrive, tInstances.kRobotDriveSwerve_AdvantageKit);

    // Phoenix signals for wheel/steer positions are sampled on a dedicated thread. This improves
    // odometry timing beyond the scheduler's normal 20 ms loop; periodic() drains the samples.
    PhoenixOdometryThread.getInstance().start();

    // Configure AutoBuilder for PathPlanner
    AutoBuilder.configure(
        this::getPose,
        this::setPose,
        this::getChassisSpeeds,
        this::runVelocity,
        new PPHolonomicDriveController(
            // ? Had Kp @ 0.12 it was ~1 inch off
            // TODO 79 GOAL
            // ! Kp @ 0.0875 = 83
            // ! Kp @ 0.1 = 78 & 79 & 79.5
            // ! Kp @ 0.12 = 78
            // ! Kp @ 0.095 = 78.75 & 78.25
            new PIDConstants(0.095, 0.0, 0.0), new PIDConstants(5.0, 0.0, 0.0)),
        PP_CONFIG,
        () -> DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red,
        this);
    Pathfinding.setPathfinder(new LocalADStarAK());
    PathPlannerLogging.setLogActivePathCallback(
        (activePath) -> {
          Logger.recordOutput("Odometry/Trajectory", activePath.toArray(new Pose2d[0]));
        });
    PathPlannerLogging.setLogTargetPoseCallback(
        (targetPose) -> {
          Logger.recordOutput("Odometry/TrajectorySetpoint", targetPose);
        });

    // Configure SysId
    sysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                null,
                null,
                null,
                (state) -> Logger.recordOutput("Drive/SysIdState", state.toString())),
            new SysIdRoutine.Mechanism(
                (voltage) -> runCharacterization(voltage.in(Volts)), null, this));
  }

  @Override
  public void periodic() {
    odometryLock.lock(); // Prevents odometry updates while reading data
    gyroIO.updateInputs(gyroInputs);
    Logger.processInputs("Drive/Gyro", gyroInputs);
    for (var module : modules) {
      module.periodic();
    }
    odometryLock.unlock();

    // Stop moving when disabled
    if (DriverStation.isDisabled()) {
      for (var module : modules) {
        module.stop();
      }
    }

    // Log empty setpoint states when disabled
    if (DriverStation.isDisabled()) {
      Logger.recordOutput("SwerveStates/Setpoints", new SwerveModuleState[] {});
      Logger.recordOutput("SwerveStates/SetpointsOptimized", new SwerveModuleState[] {});
    }

    // Integrate every synchronized sample, correcting the wheel-derived pose with gyro yaw when
    // available. If the gyro is disconnected, wheel kinematics estimate the missing yaw change.
    double[] sampleTimestamps =
        modules[0].getOdometryTimestamps(); // All signals are sampled together
    int sampleCount = sampleTimestamps.length;
    for (int i = 0; i < sampleCount; i++) {
      // Read wheel positions and deltas from each module
      SwerveModulePosition[] modulePositions = new SwerveModulePosition[4];
      SwerveModulePosition[] moduleDeltas = new SwerveModulePosition[4];
      for (int moduleIndex = 0; moduleIndex < 4; moduleIndex++) {
        modulePositions[moduleIndex] = modules[moduleIndex].getOdometryPositions()[i];
        moduleDeltas[moduleIndex] =
            new SwerveModulePosition(
                modulePositions[moduleIndex].distanceMeters
                    - lastModulePositions[moduleIndex].distanceMeters,
                modulePositions[moduleIndex].angle);
        lastModulePositions[moduleIndex] = modulePositions[moduleIndex];
      }

      // Update gyro angle
      if (gyroInputs.connected) {
        // Use the real gyro angle
        rawGyroRotation = gyroInputs.odometryYawPositions[i];
      } else {
        // Use the angle delta from the kinematics and module deltas
        Twist2d twist = kinematics.toTwist2d(moduleDeltas);
        rawGyroRotation = rawGyroRotation.plus(new Rotation2d(twist.dtheta));
      }

      // Timestamped updates let WPILib insert the measurement at its actual acquisition time,
      // which matters when camera observations arrive later than the wheel/gyro samples.
      poseEstimator.updateWithTime(sampleTimestamps[i], rawGyroRotation, modulePositions);
    }

    // Update gyro alert
    gyroDisconnectedAlert.set(!gyroInputs.connected && Constants.currentMode != Mode.SIM);
  }

  /**
   * Runs the drive at the desired velocity.
   *
   * @param speeds Speeds in meters/sec
   */
  public void runVelocity(ChassisSpeeds speeds) {
    // Discretization compensates for the fact that motors hold a command over a finite 20 ms step.
    // Kinematics then produces one speed/angle pair per corner, and desaturation keeps all wheel
    // speeds within the maximum achievable value while preserving their ratios.
    ChassisSpeeds discreteSpeeds = ChassisSpeeds.discretize(speeds, 0.02);
    SwerveModuleState[] setpointStates = kinematics.toSwerveModuleStates(discreteSpeeds);
    SwerveDriveKinematics.desaturateWheelSpeeds(setpointStates, TunerConstants.kSpeedAt12Volts);

    // Log unoptimized setpoints and setpoint speeds
    Logger.recordOutput("SwerveStates/Setpoints", setpointStates);
    Logger.recordOutput("SwerveChassisSpeeds/Setpoints", discreteSpeeds);

    // Send setpoints to modules
    for (int i = 0; i < 4; i++) {
      modules[i].runSetpoint(setpointStates[i]);
    }

    // Log optimized setpoints (runSetpoint mutates each state)
    Logger.recordOutput("SwerveStates/SetpointsOptimized", setpointStates);
  }

  /** Runs the drive in a straight line with the specified drive output. */
  public void runCharacterization(double output) {
    for (int i = 0; i < 4; i++) {
      modules[i].runCharacterization(output);
    }
  }

  /** Stops the drive. */
  public void stop() {
    runVelocity(new ChassisSpeeds());
  }

  /**
   * Stops the drive and turns the modules to an X arrangement to resist movement. The modules will
   * return to their normal orientations the next time a nonzero velocity is requested.
   */
  public void stopWithX() {
    Rotation2d[] headings = new Rotation2d[4];
    for (int i = 0; i < 4; i++) {
      headings[i] = getModuleTranslations()[i].getAngle();
    }
    kinematics.resetHeadings(headings);
    stop();
  }

  /** Returns a command to run a quasistatic test in the specified direction. */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return run(() -> runCharacterization(0.0))
        .withTimeout(1.0)
        .andThen(sysId.quasistatic(direction));
  }

  /** Returns a command to run a dynamic test in the specified direction. */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return run(() -> runCharacterization(0.0)).withTimeout(1.0).andThen(sysId.dynamic(direction));
  }

  /** Returns the module states (turn angles and drive velocities) for all of the modules. */
  @AutoLogOutput(key = "SwerveStates/Measured")
  private SwerveModuleState[] getModuleStates() {
    SwerveModuleState[] states = new SwerveModuleState[4];
    for (int i = 0; i < 4; i++) {
      states[i] = modules[i].getState();
    }
    return states;
  }

  /** Returns the module positions (turn angles and drive positions) for all of the modules. */
  private SwerveModulePosition[] getModulePositions() {
    SwerveModulePosition[] states = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      states[i] = modules[i].getPosition();
    }
    return states;
  }

  /** Returns the measured chassis speeds of the robot. */
  @AutoLogOutput(key = "SwerveChassisSpeeds/Measured")
  private ChassisSpeeds getChassisSpeeds() {
    return kinematics.toChassisSpeeds(getModuleStates());
  }

  /** Returns the position of each module in radians. */
  public double[] getWheelRadiusCharacterizationPositions() {
    double[] values = new double[4];
    for (int i = 0; i < 4; i++) {
      values[i] = modules[i].getWheelRadiusCharacterizationPosition();
    }
    return values;
  }

  /** Returns the average velocity of the modules in rotations/sec (Phoenix native units). */
  public double getFFCharacterizationVelocity() {
    double output = 0.0;
    for (int i = 0; i < 4; i++) {
      output += modules[i].getFFCharacterizationVelocity() / 4.0;
    }
    return output;
  }

  public boolean printHealth() {
    boolean gyroOk = gyroInputs.connected || Constants.currentMode != Mode.REAL;
    boolean allGood = gyroOk;

    System.out.println("Drive:");
    System.out.println("  Gyro: " + (gyroOk ? "GOOD" : "BAD"));
    for (int i = 0; i < modules.length; i++) {
      boolean moduleOk =
          modules[i].isDriveConnected()
              && modules[i].isTurnConnected()
              && modules[i].isTurnEncoderConnected();
      System.out.println("  Module " + i + ": " + (moduleOk ? "GOOD" : "BAD"));
      if (!moduleOk) {
        System.out.println("    Drive motor: " + (modules[i].isDriveConnected() ? "GOOD" : "BAD"));
        System.out.println("    Turn motor: " + (modules[i].isTurnConnected() ? "GOOD" : "BAD"));
        System.out.println(
            "    Turn encoder: " + (modules[i].isTurnEncoderConnected() ? "GOOD" : "BAD"));
      }
      allGood = allGood && moduleOk;
    }

    return allGood;
  }

  public Command motorResponseTest() {
    return Commands.sequence(
            Commands.runOnce(
                () ->
                    System.out.printf(
                        "Drive velocity check: target=%.2f m/s, tolerance=+/-%.2f m/s%n",
                        TEST_TARGET_METERS_PER_SEC, TEST_VELOCITY_TOLERANCE_METERS_PER_SEC)),
            Commands.run(
                    () -> runVelocity(new ChassisSpeeds(TEST_TARGET_METERS_PER_SEC, 0.0, 0.0)),
                    this)
                .withTimeout(1.5),
            Commands.runOnce(this::printMotorResponseHealth),
            Commands.runOnce(this::startTurnResponseTest),
            Commands.run(this::runTurnResponseTest, this).withTimeout(1.5),
            Commands.runOnce(this::printTurnResponseHealth))
        .finallyDo(this::stop);
  }

  private void printMotorResponseHealth() {
    boolean allGood = true;

    for (int i = 0; i < modules.length; i++) {
      double appliedVolts = Math.abs(modules[i].getDriveAppliedVolts());
      double velocityMetersPerSec = Math.abs(modules[i].getVelocityMetersPerSec());
      double errorMetersPerSec = Math.abs(velocityMetersPerSec - TEST_TARGET_METERS_PER_SEC);
      boolean moduleOk =
          modules[i].isDriveConnected()
              && errorMetersPerSec <= TEST_VELOCITY_TOLERANCE_METERS_PER_SEC;

      System.out.printf(
          "  Drive module %d velocity: %s (target=%.2f m/s, measured=%.2f m/s,"
              + " error=%.2f m/s, applied=%.2f V)%n",
          i,
          moduleOk ? "GOOD" : "BAD",
          TEST_TARGET_METERS_PER_SEC,
          velocityMetersPerSec,
          errorMetersPerSec,
          appliedVolts);
      allGood = allGood && moduleOk;
    }

    System.out.println("Drive velocity overall: " + (allGood ? "GOOD" : "BAD"));
  }

  private void startTurnResponseTest() {
    System.out.printf(
        "Drive wheel turn check: target movement=%.2f rotations, tolerance=+/-%.2f rotations%n",
        TEST_TURN_DELTA_ROT, TEST_TURN_TOLERANCE_ROT);

    for (int i = 0; i < modules.length; i++) {
      turnTestStartAngles[i] = modules[i].getAngle();
      turnTestTargetAngles[i] =
          turnTestStartAngles[i].plus(Rotation2d.fromRotations(TEST_TURN_DELTA_ROT));
    }
  }

  private void runTurnResponseTest() {
    for (int i = 0; i < modules.length; i++) {
      modules[i].runTurnPosition(turnTestTargetAngles[i]);
    }
  }

  private void printTurnResponseHealth() {
    boolean allGood = true;

    for (int i = 0; i < modules.length; i++) {
      double movedRot =
          Math.abs(modules[i].getAngle().minus(turnTestStartAngles[i]).getRotations());
      double errorRot =
          Math.abs(modules[i].getAngle().minus(turnTestTargetAngles[i]).getRotations());
      boolean moduleOk =
          modules[i].isTurnConnected()
              && modules[i].isTurnEncoderConnected()
              && movedRot >= TEST_TURN_MIN_MOVEMENT_ROT
              && errorRot <= TEST_TURN_TOLERANCE_ROT;

      System.out.printf(
          "  Drive module %d turn: %s (moved=%.2f rot, error=%.2f rot)%n",
          i, moduleOk ? "GOOD" : "BAD", movedRot, errorRot);
      allGood = allGood && moduleOk;
    }

    System.out.println("Drive wheel turn overall: " + (allGood ? "GOOD" : "BAD"));
  }

  /** Returns the current odometry pose. */
  @AutoLogOutput(key = "Odometry/Robot")
  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  /** Returns the current odometry rotation. */
  public Rotation2d getRotation() {
    return getPose().getRotation();
  }

  /** Resets the current odometry pose. */
  public void setPose(Pose2d pose) {
    poseEstimator.resetPosition(rawGyroRotation, getModulePositions(), pose);
  }

  /** Adds a new timestamped vision measurement. */
  public void addVisionMeasurement(
      Pose2d visionRobotPoseMeters,
      double timestampSeconds,
      Matrix<N3, N1> visionMeasurementStdDevs) {
    poseEstimator.addVisionMeasurement(
        visionRobotPoseMeters, timestampSeconds, visionMeasurementStdDevs);
  }

  /** Returns the maximum linear speed in meters per sec. */
  public double getMaxLinearSpeedMetersPerSec() {
    return TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
  }

  /** Returns the maximum angular speed in radians per sec. */
  public double getMaxAngularSpeedRadPerSec() {
    return getMaxLinearSpeedMetersPerSec() / DRIVE_BASE_RADIUS;
  }

  /** Returns an array of module translations. */
  public static Translation2d[] getModuleTranslations() {
    return new Translation2d[] {
      new Translation2d(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
      new Translation2d(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY),
      new Translation2d(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
      new Translation2d(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY)
    };
  }
}
