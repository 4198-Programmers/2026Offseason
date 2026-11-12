package frc.robot.subsystems.hood;

import java.util.function.DoubleSupplier;

import com.team4198.lib.subsystems.SimpleMotorSubsystem;

import edu.wpi.first.wpilibj2.command.Command;

public class HoodSubsystem extends SimpleMotorSubsystem {
    public HoodSubsystem() {
        super(HoodConstants.CONSTANTS);

        leader.resetPosition(0);
    }

    public Command angleTo(DoubleSupplier rotations) {
        return run(
            () -> {
                leader.setPosition(rotations.getAsDouble());

                if (leader.getCurrent() > HoodConstants.CURRENT_SPIKE_THRESHOLD) {
                    leader.resetPosition(0);
                }
            }
        );
    }
}
