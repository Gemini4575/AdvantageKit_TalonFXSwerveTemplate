package frc.robot.subsystems.topdeck.elevator;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public class Elevator extends SubsystemBase {
  public enum Setpoint {
    L3(4.2322),
    L2(3.25),
    L1(2.3524),
    Middle(2.0),
    Intake(1.0),
    Bottom1(0.5),
    Bottom2(0.1),
    Resting(1.0);

    public final Angle target;

    private Setpoint(double rotations) {
      target = Rotations.of(rotations);
    }
  }

  private final ElevatorIO io;
  private final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();
  private Setpoint targetRead = Setpoint.Bottom2;

  public Elevator(ElevatorIO io) {
    this.io = io;
    setDefaultCommand(holdPosition());
  }

  public Angle getPosition() {
    return Rotations.of(inputs.positionRotations);
  }

  public AngularVelocity getVelocity() {
    return RotationsPerSecond.of(inputs.velocityRotationsPerSecond);
  }

  public Command holdPosition() {
    return run(() -> io.setPosition(inputs.positionRotations));
  }

  public Command goToSetpoint(Supplier<Setpoint> setpoint) {
    Setpoint target = setpoint.get();
    return run(() -> {
          targetRead = target;
          io.setPosition(target.target.in(Rotations));
        })
        .until(() -> Math.abs(inputs.positionRotations - target.target.in(Rotations)) < 0.2)
        .andThen(holdPosition());
  }

  public Command manualDrive(DoubleSupplier output) {
    return run(() -> io.setOpenLoop(output.getAsDouble()));
  }

  public Command calibrateZero() {
    return run(() -> io.setOpenLoop(-0.1))
        .until(
            () ->
                Math.abs(inputs.velocityRotationsPerSecond) < 1.0
                    && Math.abs(inputs.torqueCurrentAmps) > 10.0)
        .andThen(runOnce(io::zeroPosition));
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Elevator", inputs);
    SmartDashboard.putNumber("Elevator Position", inputs.positionRotations);
    SmartDashboard.putNumber("Elevator Setpoint", targetRead.target.in(Rotations));
  }
}
