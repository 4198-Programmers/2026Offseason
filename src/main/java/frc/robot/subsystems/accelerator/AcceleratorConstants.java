package frc.robot.subsystems.accelerator;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.team4198.lib.subsystems.Motor;
import com.team4198.lib.subsystems.SimpleMotorSubsystemConstants;

public class AcceleratorConstants {
    
    public static final double MOTOR_SPEED = -0.5;

    public static final SimpleMotorSubsystemConstants CONSTANTS = new SimpleMotorSubsystemConstants("Accelerator Subsystem");

    static {
        CONSTANTS.setLeader(
            new Motor(4, MotorType.kBrushless)
        );
    }
}
