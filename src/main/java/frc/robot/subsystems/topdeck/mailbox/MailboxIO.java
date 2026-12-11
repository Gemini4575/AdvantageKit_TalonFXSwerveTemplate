package frc.robot.subsystems.topdeck.mailbox;

import org.littletonrobotics.junction.AutoLog;

public interface MailboxIO {
  @AutoLog
  public static class MailboxIOInputs {
    public boolean rollerOneConnected = false;
    public boolean rollerTwoConnected = false;
    public boolean positionMotorConnected = false;
    public double rollerOneAppliedVolts = 0.0;
    public double rollerTwoAppliedVolts = 0.0;
    public double positionRotations = 0.0;
    public double positionAppliedVolts = 0.0;
  }

  default void updateInputs(MailboxIOInputs inputs) {}

  default void setRollerOne(double output) {}

  default void setRollerTwo(double output) {}

  default boolean setMailboxOpenLoopUntilSetpointDown() {
    return false;
  }

  default boolean setMailboxOpenLoopUntilSetpointUp() {
    return false;
  }

  default void stopPositionMotor() {}

  default void runPositionMotor(double speed) {}
}
