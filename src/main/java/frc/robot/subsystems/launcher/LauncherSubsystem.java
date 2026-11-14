package frc.robot.subsystems.launcher;

import java.util.function.DoubleSupplier;

import com.team4198.lib.subsystems.SimpleMotorSubsystem;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;

public class LauncherSubsystem extends SimpleMotorSubsystem {

    private DoubleSupplier metersToHub;
    
    public LauncherSubsystem(DoubleSupplier metersToHub) {
        super(LauncherConstants.CONSTANTS);

        this.metersToHub = metersToHub;
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber(getName() + "/rpm", getVelocity());

        SmartDashboard.putNumber(getName() + "/setpoint", getSetpoint());
    }

    public Command runWithInterpolation() {
        return runEnd(
            () -> {
                leader.setRPM(
                    ShotCalculator.getRPM(
                        metersToHub.getAsDouble()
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

    public boolean isNearSetpoint() {
        return Math.abs(getError()) < 0.05 * Math.abs(getSetpoint());
    }
}
