package frc.robot.subsystems.topdeck.elevator;

import edu.wpi.first.wpilibj.Timer;

/** Lightweight elevator model for simulation when running without Phoenix hardware simulation. */
public class ElevatorIOSim implements ElevatorIO {
  private double positionRotations;
  private double velocityRotationsPerSecond;
  private double targetRotations;
  private double openLoop;
  private double lastUpdate = Timer.getFPGATimestamp();

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    double now = Timer.getFPGATimestamp();
    double dt = Math.min(now - lastUpdate, 0.05);
    lastUpdate = now;
    double maxVelocity = positionRotations < 1.0 ? 2.5 : 10.0;
    double desiredVelocity =
        openLoop != 0.0
            ? openLoop * maxVelocity
            : Math.copySign(
                Math.min(maxVelocity, Math.abs(targetRotations - positionRotations) * 4.0),
                targetRotations - positionRotations);
    velocityRotationsPerSecond = desiredVelocity;
    positionRotations += velocityRotationsPerSecond * dt;
    inputs.motorConnected = true;
    inputs.positionRotations = positionRotations;
    inputs.velocityRotationsPerSecond = velocityRotationsPerSecond;
    inputs.torqueCurrentAmps = Math.abs(desiredVelocity) > 0 ? 12.0 : 0.0;
    inputs.appliedVolts = openLoop * 12.0;
  }

  @Override
  public void setPosition(double rotations) {
    targetRotations = rotations;
    openLoop = 0.0;
  }

  @Override
  public void setOpenLoop(double output) {
    openLoop = output;
  }

  @Override
  public void zeroPosition() {
    positionRotations = 0.0;
    targetRotations = 0.0;
  }
}
