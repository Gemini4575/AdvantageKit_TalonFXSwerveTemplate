package frc.robot.subsystems.topdeck.elevator;

import org.littletonrobotics.junction.AutoLog;

public interface ElevatorIO {
  @AutoLog
  class ElevatorIOInputs {
    public boolean motorConnected = false;
    public double positionRotations = 0.0;
    public double velocityRotationsPerSecond = 0.0;
    public double torqueCurrentAmps = 0.0;
    public double appliedVolts = 0.0;
  }

  default void updateInputs(ElevatorIOInputs inputs) {}

  /** Sets a positive-up position in mechanism rotations. */
  default void setPosition(double rotations) {}

  /** Sets an open-loop output from -1.0 to 1.0. */
  default void setOpenLoop(double output) {}

  default void zeroPosition() {}
}
