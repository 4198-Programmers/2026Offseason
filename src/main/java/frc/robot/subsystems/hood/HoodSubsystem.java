package frc.robot.subsystems.hood;

import java.util.function.DoubleSupplier;

import com.team4198.lib.subsystems.SimpleMotorSubsystem;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.launcher.LauncherConstants;
import frc.robot.subsystems.launcher.ShotCalculator;

public class HoodSubsystem extends SimpleMotorSubsystem {

    private DoubleSupplier metersToHub;

    public HoodSubsystem(DoubleSupplier metersToHub) {
        super(HoodConstants.CONSTANTS);

        this.metersToHub = metersToHub;

        leader.resetPosition(0);
    }

    public Command runWithInterpolation() {
        return run(
            () -> {
                leader.setPosition(
                    ShotCalculator.getAngle(
                        metersToHub.getAsDouble()
                    )
                );

                if (leader.getCurrent() > HoodConstants.CURRENT_SPIKE_THRESHOLD) {
                    leader.resetPosition(0);
                }
            }
        );
    }

    public Command goToDefaultPosition() {
        return runEnd(
            () -> leader.setPosition(
                ShotCalculator.getAngle(LauncherConstants.MANUAL_LAUNCH_DISTANCE)
            ),
            leader::stop
        );
    }

    public Command defaultCommand(DoubleSupplier pct) {
        return runEnd(
            () -> {
                leader.setPct(pct.getAsDouble());

                if (leader.getCurrent() > HoodConstants.CURRENT_SPIKE_THRESHOLD) {
                    leader.resetPosition(0);
                }
            },
            leader::stop

        );
    }
}
