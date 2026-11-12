package frc.robot.subsystems.transfer;

import com.team4198.lib.subsystems.SimpleMotorSubsystem;

import edu.wpi.first.wpilibj2.command.Command;

public class TransferSubsystem extends SimpleMotorSubsystem {
    public TransferSubsystem() {
        super(TransferConstants.CONSTANTS);
    }

    public Command intake() {
        return setPct(TransferConstants.MOTOR_SPEED);
    }

    public Command outtake() {
        return setPct(-TransferConstants.MOTOR_SPEED);
    }
}
