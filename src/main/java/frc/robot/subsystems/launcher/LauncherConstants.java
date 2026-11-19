package frc.robot.subsystems.launcher;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.team4198.lib.subsystems.Motor;
import com.team4198.lib.subsystems.SimpleMotorSubsystemConstants;

public class LauncherConstants {

    public static final int MAX_RPM = 5676;

    public static final int DEFAULT_RPM = 2650;

    public static final double MANUAL_LAUNCH_DISTANCE = 1.5;

    public static final SimpleMotorSubsystemConstants CONSTANTS = new SimpleMotorSubsystemConstants("Launcher Subsystem");

    static {

        CONSTANTS.setLeader(
            new Motor(6, MotorType.kBrushless)
            .pid(0.001, 0, 0.0001)
            .kV(1.0 / MAX_RPM)
        );

        CONSTANTS.addFollower(
            new Motor(17, MotorType.kBrushless),
            true
        );
    }
}