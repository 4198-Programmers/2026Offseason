package frc.robot.subsystems.hood;

import com.team4198.lib.subsystems.SimpleMotorSubsystem;
import com.team4198.lib.util.RobotInfo;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.FieldConstants;
import frc.robot.subsystems.launcher.LauncherConstants;
import frc.robot.subsystems.launcher.ShotCalculator;
import frc.robot.subsystems.swerve.SwerveSubsystem;

public class HoodSubsystem extends SimpleMotorSubsystem {

    private final SwerveSubsystem swerve;

    public HoodSubsystem(SwerveSubsystem swerve) {
        super(HoodConstants.CONSTANTS);

        this.swerve = swerve;

        leader.resetPosition(0);
    }

    public Command runWithInterpolation() {
        return run(
            () -> {
                leader.setPosition(
                    ShotCalculator.getAngle(
                        swerve.getDistMetersTo(
                            RobotInfo.isRedAlliance() 
                                ? FieldConstants.RED_HUB_POSITION 
                                : FieldConstants.BLUE_HUB_POSITION
                            )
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
}
