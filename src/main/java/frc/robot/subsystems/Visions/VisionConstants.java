package frc.robot.subsystems.Visions;

import static edu.wpi.first.units.Units.Degrees;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;

public class VisionConstants{

    public static final String camera_name = "Super cool camera";
    public static final Distance X_OFFSET = Inches.of(0);
    public static final Distance Y_OFFSET = Inches.of(0);
    public static final Distance Z_OFFSET = Inches.of(0);
    public static final Angle THETA_X_OFFSET = Degrees.of(0);
    public static final Angle THETA_Y_OFFSET = Degrees.of(0);
    public static final Angle THETA_Z_OFFSET = Degrees.of(0);
    public static final double[] LIMELIGHT_POSE = {
           X_OFFSET.in(Meters),
           Y_OFFSET.in(Meters),
           Z_OFFSET.in(Meters),
           THETA_X_OFFSET.in(Degrees),
           THETA_Y_OFFSET.in(Degrees),
           THETA_Z_OFFSET.in(Degrees),
    };
}
