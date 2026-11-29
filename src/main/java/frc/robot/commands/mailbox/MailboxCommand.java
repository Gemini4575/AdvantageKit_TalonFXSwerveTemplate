package frc.robot.commands.mailbox;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.States;
import frc.robot.subsystems.topdeck.mailbox.Mailbox;

public class MailboxCommand extends Command {
  private final Mailbox mailbox;
  private boolean past;

  public MailboxCommand(Mailbox mailbox) {
    this.mailbox = mailbox;
    past = States.MAILBOX_OPEN;
    addRequirements(mailbox);
  }

  @Override
  public void initialize() {
    past = States.MAILBOX_OPEN;
  }

  @Override
  public void execute() {
    // Example: Set rollers to a specific speed
    mailbox.togglePosition();
  }

  @Override
  public void end(boolean interrupted) {}

  @Override
  public boolean isFinished() {
    return past == !States.MAILBOX_OPEN; // This command runs until interrupted
  }
}
