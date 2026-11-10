package com.team4198.lib.util;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;

public class RobotInfo {
    
    public static boolean isRedAlliance() {
        return (DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red)
            ? true
            : false;
    }

    public static boolean isBlueAlliance() {
        return !isRedAlliance();
    }

    public static int getMatchNumber() {
        return DriverStation.getMatchNumber();
    }
}