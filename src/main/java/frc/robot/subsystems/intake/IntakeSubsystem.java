package frc.robot.subsystems.intake;

import com.team4198.lib.subsystems.SimpleMotorSubsystem;

import edu.wpi.first.wpilibj2.command.Command;

public class IntakeSubsystem extends SimpleMotorSubsystem {
    public IntakeSubsystem() {
        super(IntakeConstants.CONSTANTS);
    }

    public Command intake() {
        return setPct(IntakeConstants.INTAKE_SPEED);
    }

    public Command outtake() {
        return setPct(IntakeConstants.OUTTAKE_SPEED);
    }
}
