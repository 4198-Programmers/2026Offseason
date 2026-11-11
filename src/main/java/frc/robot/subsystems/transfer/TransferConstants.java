package frc.robot.subsystems.transfer;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.team4198.lib.subsystems.Motor;
import com.team4198.lib.subsystems.SimpleMotorSubsystemConstants;

public class TransferConstants {
    public static final double MOTOR_SPEED = -0.5;

    public static final SimpleMotorSubsystemConstants CONSTANTS = new SimpleMotorSubsystemConstants("Transfer Subsystem");

    static {
        CONSTANTS.setLeader(
            new Motor(15, MotorType.kBrushless)
        );
    }
}
