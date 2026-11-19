package frc.robot.subsystems.launcher;

import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import frc.robot.subsystems.hood.HoodConstants;

public final class ShotCalculator {
    
    private static final InterpolatingDoubleTreeMap RPM_MAP = new InterpolatingDoubleTreeMap();

    private static final InterpolatingDoubleTreeMap ANGLE_MAP = new InterpolatingDoubleTreeMap();

    static {
        RPM_MAP.put(2.0, 2680.0+300.0);
        RPM_MAP.put(3.0, 2970.0+300.0);
        RPM_MAP.put(4.0, 3075.0+300.0);
        RPM_MAP.put(5.0, 3330.0+300.0);

        ANGLE_MAP.put(1.5, 0.0);
        ANGLE_MAP.put(5.5, HoodConstants.MAX_HOOD_ANGLE);
    }

    private ShotCalculator() {}

    public static double getRPM(double distMeters) {
        return RPM_MAP.get(distMeters);
    }

    public static double getAngle(double distMeters) {
        return ANGLE_MAP.get(distMeters);
    }
}