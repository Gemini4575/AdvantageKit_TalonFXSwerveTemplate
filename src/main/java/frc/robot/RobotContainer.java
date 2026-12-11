// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.auto.MoveBackwardsSlow;
import frc.robot.commands.auto.MoveForwardSlow;
import frc.robot.commands.elevator.Bottom;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import frc.robot.subsystems.topdeck.elevator.Elevator;
import frc.robot.subsystems.topdeck.intake.Intake;
import frc.robot.subsystems.topdeck.intake.IntakeIONeo;
import frc.robot.subsystems.topdeck.intake.IntakeIOSim;
import frc.robot.subsystems.topdeck.intake.IntakeIOSpark;
import frc.robot.subsystems.topdeck.intake.intakeIO;
import frc.robot.subsystems.topdeck.mailbox.Mailbox;
import frc.robot.subsystems.topdeck.mailbox.MailboxIO;
import frc.robot.subsystems.topdeck.mailbox.MailboxIOSpark;
import frc.robot.util.AutoPreview;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/** Declares the robot's active subsystems, controls, and autonomous chooser. */
public class RobotContainer {
  private static final double SLOW_DRIVE_SCALE = 0.5;

  private final Drive drive;
  private final Intake intake;
  private final Elevator elevator;
  private final Mailbox mailbox;
  private final Joystick driver = new Joystick(0);
  private final Joystick operator = new Joystick(1);
  private final XboxController debug = new XboxController(2);
  private final LoggedDashboardChooser<Command> autoChooser;
  private final AutoPreview autoPreview;

  /** The container for the robot. */
  public RobotContainer() {
    switch (Constants.currentMode) {
      case REAL:
        drive =
            new Drive(
                new GyroIOPigeon2(),
                new ModuleIOTalonFX(TunerConstants.FrontLeft),
                new ModuleIOTalonFX(TunerConstants.FrontRight),
                new ModuleIOTalonFX(TunerConstants.BackLeft),
                new ModuleIOTalonFX(TunerConstants.BackRight));
        intake = new Intake(new IntakeIOSpark(), new IntakeIONeo());
        elevator = new Elevator();
        mailbox = new Mailbox(new MailboxIOSpark());
        break;

      case SIM:
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIOSim(TunerConstants.FrontLeft),
                new ModuleIOSim(TunerConstants.FrontRight),
                new ModuleIOSim(TunerConstants.BackLeft),
                new ModuleIOSim(TunerConstants.BackRight));
        intake = new Intake(new IntakeIOSim(), new IntakeIOSim());
        elevator = new Elevator();
        mailbox = new Mailbox(new MailboxIO() {});
        break;

      default:
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {});
        intake = new Intake(new intakeIO() {}, new intakeIO() {});
        elevator = new Elevator();
        mailbox = new Mailbox(new MailboxIO() {});
        break;
    }

    autoChooser = new LoggedDashboardChooser<>("Auto Choices", AutoBuilder.buildAutoChooser());
    autoPreview = new AutoPreview(autoChooser);
    SmartDashboard.putData("Auto Choices", autoChooser.getSendableChooser());
    configureButtonBindings();
  }

  private void configureButtonBindings() {
    drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            drive, () -> -driver.getX(), () -> -driver.getY(), () -> -driver.getTwist()));

    elevator.setDefaultCommand(elevator.holdPosition());

    mailbox.setDefaultCommand(mailbox.runPositionMotor(() -> debug.getLeftY()));

    new Trigger(() -> driver.getPOV() == 0)
        .whileTrue(
            DriveCommands.joystickDrive(
                drive,
                () -> driver.getY() * SLOW_DRIVE_SCALE,
                () -> driver.getX() * SLOW_DRIVE_SCALE,
                () -> -driver.getTwist() * SLOW_DRIVE_SCALE));

    new JoystickButton(driver, 8).onTrue(Commands.runOnce(drive::stopWithX, drive));
    new JoystickButton(driver, 6)
        .onTrue(
            Commands.runOnce(
                () -> drive.setPose(new Pose2d(drive.getPose().getTranslation(), Rotation2d.kZero)),
                drive));
    new JoystickButton(driver, 7)
        .whileTrue(
            DriveCommands.joystickDriveAtRelativeAngle(
                drive, () -> driver.getY(), () -> driver.getX(), Rotation2d.fromDegrees(90.0)));
    new JoystickButton(driver, 12)
        .whileTrue(
            DriveCommands.joystickDriveAtRelativeAngle(
                drive, () -> driver.getY(), () -> driver.getX(), Rotation2d.fromDegrees(180.0)));

    /* Elevator Buttons */
    new JoystickButton(operator, 8).onTrue(new Bottom(elevator));

    new JoystickButton(operator, 14).onTrue(elevator.goToSetpoint(() -> Elevator.Setpoint.Intake));

    new JoystickButton(operator, 7).onTrue(elevator.goToSetpoint(() -> Elevator.Setpoint.L1));

    new JoystickButton(operator, 20).onTrue(elevator.goToSetpoint(() -> Elevator.Setpoint.L2));

    new JoystickButton(operator, 19).onTrue(elevator.goToSetpoint(() -> Elevator.Setpoint.L3));

    /* Intake: lower and run only while held; raising completes after the up setpoint is reached. */
    new JoystickButton(operator, 10).whileTrue(intake.lowerAndIntakeWhileHeld());
    new JoystickButton(operator, 17).onTrue(intake.raiseToStore());

    /* Mailbox buttons: rollers run while held; button 3 toggles the position motor target. */
    new JoystickButton(operator, 11)
        .whileTrue(Commands.runEnd((() -> mailbox.setRollerOne(1.0)), mailbox::stopRollerOne))
        .whileTrue((Commands.runEnd(() -> mailbox.setRollerTwo(1.0), mailbox::stopRollerTwo)));

    new JoystickButton(operator, 15)
        .whileTrue(Commands.runEnd(() -> mailbox.setRollerOne(-1.0), mailbox::stopRollerOne));

    new JoystickButton(operator, 18)
        .whileTrue(
            Commands.runEnd(() -> mailbox.setRollerTwo(-1.0), mailbox::stopRollerTwo)
                .alongWith(
                    Commands.run(
                        () -> {
                          intake.outtake();
                        })));

    // new JoystickButton(operator, 14).onTrue(new IntakeD)
  }

  /**
   * @return the autonomous command selected on the dashboard.
   */
  public Command getAutonomousCommand() {
    return new SequentialCommandGroup(
        intake.CmoveDownToIntakeC(),
        Commands.race(
            elevator.goToSetpoint(() -> Elevator.Setpoint.Middle), mailbox.ensureClosed()),
        intake.raiseToStore(),
        new MoveForwardSlow(drive, () -> 1.2),
        Commands.race(elevator.goToSetpoint(() -> Elevator.Setpoint.L2), mailbox.ensureOpen()),
        Commands.runEnd(() -> mailbox.setRollerOne(1.0), mailbox::stopRollerOne).withTimeout(0.5),
        Commands.runEnd(() -> mailbox.setRollerOne(-1.0), mailbox::stopRollerOne).withTimeout(1.5),
        Commands.race(elevator.goToSetpoint(() -> Elevator.Setpoint.L3), mailbox.ensureOpen()),
        Commands.runEnd(() -> mailbox.setRollerOne(1.0), mailbox::stopRollerOne).withTimeout(0.5),
        Commands.runEnd(() -> mailbox.setRollerOne(-1.0), mailbox::stopRollerOne).withTimeout(1.5),
        new MoveBackwardsSlow(drive, () -> 1.2),
        intake.CmoveDownToIntakeC(),
        Commands.parallel(new Bottom(elevator), mailbox.ensureClosed()));
  }

  /** Updates the dashboard autonomous preview. Call this while disabled. */
  public void periodic() {
    autoPreview.periodic();
  }

  public void printSubsystemHealth() {
    System.out.println("========== Subsystem Health Check ==========");
    boolean driveOk = drive.printHealth();
    boolean intakeOk = intake.printHealth();
    System.out.println("Overall robot health: " + (driveOk && intakeOk ? "GOOD" : "BAD"));
    System.out.println("============================================");
  }

  public Command getSubsystemTestCommand() {
    return Commands.sequence(
        Commands.runOnce(
            () -> System.out.println("Keep the robot safely lifted: running subsystem checks.")),
        drive.motorResponseTest(),
        intake.motorResponseTest(),
        Commands.runOnce(() -> System.out.println("Subsystem checks complete.")));
  }
}
