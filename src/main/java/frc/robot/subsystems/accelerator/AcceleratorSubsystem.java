package frc.robot.subsystems.accelerator;

import com.team4198.lib.subsystems.SimpleMotorSubsystem;

import edu.wpi.first.wpilibj2.command.Command;

public class AcceleratorSubsystem extends SimpleMotorSubsystem {
    public AcceleratorSubsystem() {
        super(AcceleratorConstants.CONSTANTS);
    }

    public Command runForwards() {
        return setPct(AcceleratorConstants.MOTOR_SPEED);
    }

    public Command runBackwards() {
        return setPct(-AcceleratorConstants.MOTOR_SPEED);
    }
}
