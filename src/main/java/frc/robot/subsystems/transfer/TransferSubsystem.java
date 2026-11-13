package frc.robot.subsystems.transfer;

import com.team4198.lib.subsystems.SimpleMotorSubsystem;

import edu.wpi.first.wpilibj2.command.Command;

public class TransferSubsystem extends SimpleMotorSubsystem {
    public TransferSubsystem() {
        super(TransferConstants.CONSTANTS);
    }

    public Command in() {
        return setPct(TransferConstants.MOTOR_SPEED);
    }

    public Command out() {
        return setPct(-TransferConstants.MOTOR_SPEED);
    }
}
