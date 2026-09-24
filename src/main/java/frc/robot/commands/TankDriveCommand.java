package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.TankSubsystem;

public class TankDriveCommand extends Command {

    private TankSubsystem tankSubsystem;

    private double xSpeed;
    private double zRotation;

    public TankDriveCommand(TankSubsystem tankSubsystem, double xSpeed, double zRotation){
        this.tankSubsystem = tankSubsystem;
        addRequirements(tankSubsystem);
    }

    @Override
    public void execute() {
        tankSubsystem.TankDrive(xSpeed, zRotation);
    }
    
}
