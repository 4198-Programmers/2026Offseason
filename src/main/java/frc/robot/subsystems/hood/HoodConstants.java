package frc.robot.subsystems.hood;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.team4198.lib.subsystems.Motor;
import com.team4198.lib.subsystems.SimpleMotorSubsystemConstants;

public class HoodConstants {
    public static final double MANUAL_HOOD_SPEED = 0.1;

    public static final double MAX_HOOD_ANGLE = -15;

    public static final double CURRENT_SPIKE_THRESHOLD = 6;

    public static enum TreeMap {
        ITEMONE(1.5, 0),
        ITEMTWO(5.5, MAX_HOOD_ANGLE);

        private double distanceMeters;
        private double angleRotations;

        TreeMap(double distance, double angle) {
            this.distanceMeters = distance;
            this.angleRotations = angle;
        }

        public double getDistanceMeters() {
            return distanceMeters;
        }

        public double getAngleRotations() {
            return angleRotations;
        }
    }

    public static final SimpleMotorSubsystemConstants CONSTANTS = new SimpleMotorSubsystemConstants("Hood Subsystem");

    static {
        CONSTANTS.setLeader(
            new Motor(16, MotorType.kBrushless)
                .idleMode(IdleMode.kBrake)
                .pid(1, 0, 0)
                .outputRange(-0.2, 0.2)
                .reverseSoftLimit(MAX_HOOD_ANGLE)
        );
    }
}
