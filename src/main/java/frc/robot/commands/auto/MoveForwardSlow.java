package frc.robot.commands.auto;

import java.util.function.DoubleSupplier;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.drive.Drive;

public class MoveForwardSlow extends Command{
    private final Drive drive;
    private final double seconds;
    private Timer timer = new Timer();
    public MoveForwardSlow(Drive drive, DoubleSupplier seconds){
        this.drive = drive;
        this.seconds = seconds.getAsDouble();
        addRequirements(drive);
    }

    @Override
    public void initialize(){
        drive.runVelocity(new ChassisSpeeds(0.0, 0.0, 0.0));
        timer.reset();
        timer.start();
    }

    @Override
    public void execute(){
        drive.runVelocity(new ChassisSpeeds(0.05, 0.0, 0.0));
    }


    @Override
    public boolean isFinished(){
        return timer.hasElapsed(seconds);
    }    

    @Override
    public void end(boolean interrupted){
        drive.runVelocity(new ChassisSpeeds(0.0, 0.0, 0.0));
        timer.stop();
    }
}
