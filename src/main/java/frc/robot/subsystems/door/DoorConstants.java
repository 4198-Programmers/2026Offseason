package frc.robot.subsystems.door;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.team4198.lib.subsystems.Motor;
import com.team4198.lib.subsystems.SimpleMotorSubsystemConstants;

public class DoorConstants {
    
    public static final double OPEN_DOOR_SPEED = -0.45;

    public static final double CLOSE_DOOR_SPEED = 0.35;

    public static final double REVERSE_SOFT_LIMIT = -60.7;

    public static final int LIMIT_SWITCH_ID = 9;

    public static final SimpleMotorSubsystemConstants CONSTANTS = new SimpleMotorSubsystemConstants("Door Subsystem");

    static {
        CONSTANTS.setLeader(
            new Motor(14, MotorType.kBrushless)
                .idleMode(IdleMode.kBrake)
                .pid(1, 0, 0)
                .outputRange(-0.4, 0.4)
                .reverseSoftLimit(REVERSE_SOFT_LIMIT)
        );
    }
}
