package frc.robot.commands.elevator;

import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.subsystems.topdeck.elevator.Elevator;

public class Bottom extends SequentialCommandGroup {
  public Bottom(Elevator elevator) {
    addCommands(
        elevator.goToSetpoint(() -> Elevator.Setpoint.Bottom1).withTimeout(0.5),
        elevator.goToSetpoint(() -> Elevator.Setpoint.Bottom2));
  }
}
