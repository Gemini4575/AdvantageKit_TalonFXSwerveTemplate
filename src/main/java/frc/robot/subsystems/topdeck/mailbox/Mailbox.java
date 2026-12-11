package frc.robot.subsystems.topdeck.mailbox;

import static frc.robot.Constants.MailboxConstants.POSITION_ONE_ROTATIONS;
import static frc.robot.Constants.MailboxConstants.POSITION_TWO_ROTATIONS;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.States;
import java.util.Set;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

/** Controls the mailbox rollers and its two-position mechanism. */
public class Mailbox extends SubsystemBase {
  private final MailboxIO io;
  private final MailboxIOInputsAutoLogged inputs = new MailboxIOInputsAutoLogged();
  private boolean atPositionOne = true;

  public Mailbox(MailboxIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Mailbox", inputs);
    if (DriverStation.isDisabled()) {
      stopRollers();
    }
  }

  public void setRollerOne(double output) {
    io.setRollerOne(output);
  }

  public void setRollerTwo(double output) {
    io.setRollerTwo(output);
  }

  public void setRollers(double output) {
    io.setRollerOne(output);
    io.setRollerTwo(output);
  }

  public void stopRollerOne() {
    io.setRollerOne(0.0);
  }

  public void stopRollerTwo() {
    io.setRollerTwo(0.0);
  }

  public void stopRollers() {
    io.setRollerOne(0.0);
    io.setRollerTwo(0.0);
  }

  /** Toggle the position motor between its two configured encoder targets. */
  public void togglePosition() {
    if (States.MAILBOX_OPEN) {
      io.setMailboxOpenLoopUntilSetpointUp();
    } else {
      io.setMailboxOpenLoopUntilSetpointDown();
    }
  }

  /** Move the flap out if it is currently closed. */
  public Command ensureOpen() {
    return Commands.defer(
        () ->
            inputs.positionRotations >= POSITION_TWO_ROTATIONS
                ? Commands.none()
                : Commands.run(() -> io.setMailboxOpenLoopUntilSetpointDown(), this)
                    .until(() -> inputs.positionRotations >= POSITION_TWO_ROTATIONS)
                    .finallyDo(interrupted -> io.stopPositionMotor()),
        Set.of(this));
  }

  /** Move the flap in if it is currently open. */
  public Command ensureClosed() {
    return Commands.defer(
        () ->
            inputs.positionRotations <= POSITION_ONE_ROTATIONS
                ? Commands.none()
                : Commands.run(() -> io.setMailboxOpenLoopUntilSetpointUp(), this)
                    .until(() -> inputs.positionRotations <= POSITION_ONE_ROTATIONS)
                    .finallyDo(interrupted -> io.stopPositionMotor()),
        Set.of(this));
  }

  public Command runPositionMotor(DoubleSupplier speed) {
    return Commands.run(() -> io.runPositionMotor(speed.getAsDouble()), this);
  }
}
