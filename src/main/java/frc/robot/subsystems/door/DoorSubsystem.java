package frc.robot.subsystems.door;

import com.team4198.lib.subsystems.SimpleMotorSubsystem;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj2.command.Command;

public class DoorSubsystem extends SimpleMotorSubsystem {

    private final DigitalInput limitSwitch = new DigitalInput(DoorConstants.LIMIT_SWITCH_ID);

    public DoorSubsystem() {
        super(DoorConstants.CONSTANTS);

        leader.resetPosition(0);
    }

    public Command open() {
        return runEnd(
            () -> leader.setPct(DoorConstants.OPEN_DOOR_SPEED),
            leader::stop
        );
    }

    public Command close() {
        return runEnd(
            () -> {
                if (!limitSwitch.get()) {
                    leader.resetPosition(0);
                    leader.stop();
                } else {
                    leader.setPct(DoorConstants.CLOSE_DOOR_SPEED);
                }
            },
            leader::stop
        );
    }
}
