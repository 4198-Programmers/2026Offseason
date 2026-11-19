package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;

public class VisionConstants {
    // TODO: Set limelight pose relative to robot
    public static final Pose3d LL_POSE_RELATIVE = new Pose3d(
        new Translation3d(-0.3429, -0.3429, 0.2286),
        new Rotation3d(0, 25, 135)
    );
}