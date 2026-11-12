package frc.robot.subsystems.intake;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.team4198.lib.subsystems.Motor;
import com.team4198.lib.subsystems.SimpleMotorSubsystemConstants;

public class IntakeConstants {
    public static final double INTAKE_SPEED = 1;

    public static final double OUTTAKE_SPEED = -1;

    public static final SimpleMotorSubsystemConstants CONSTANTS = new SimpleMotorSubsystemConstants("Intake Subsystem");

    static {
        CONSTANTS.setLeader(
            new Motor(3, MotorType.kBrushless)
        );
    }
}
