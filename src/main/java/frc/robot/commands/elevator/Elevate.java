package frc.robot.commands.elevator;

import java.util.function.Supplier;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.subsystems.topdeck.elevator.Elevator;
import frc.robot.subsystems.topdeck.intake.Intake;

public class Elevate extends SequentialCommandGroup{

    public Elevate(Elevator elevator, Intake intake, Supplier<Elevator.Setpoint> Setpoint){
        addCommands(
        );
        addRequirements(elevator, intake);
    }    
}
