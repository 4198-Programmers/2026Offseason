package frc.robot.subsystems.launcher;

import com.team4198.lib.subsystems.SimpleMotorSubsystem;
import com.team4198.lib.util.RobotInfo;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.FieldConstants;
import frc.robot.subsystems.swerve.SwerveSubsystem;

public class LauncherSubsystem extends SimpleMotorSubsystem {
    
    private final SwerveSubsystem swerve;

    public LauncherSubsystem(SwerveSubsystem swerve) {
        super(LauncherConstants.CONSTANTS);

        this.swerve = swerve;
    }

    public Command runWithInterpolation() {
        return runEnd(
            () -> {
                leader.setRPM(
                    ShotCalculator.getRPM(
                        swerve.getDistMetersTo(
                            RobotInfo.isRedAlliance()
                                ? FieldConstants.RED_HUB_POSITION
                                : FieldConstants.BLUE_HUB_POSITION
                        )
                    )
                );
            },
            leader::stop
        );
    }

    public Command runDefault() {
        return runEnd(
            () -> leader.setRPM(LauncherConstants.DEFAULT_RPM),
            leader::stop
        );
    }
}
