package frc.robot.subsystems.Visions;

import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class VisionSubsystem extends SubsystemBase {

    private NetworkTable limelight;

    public VisionSubsystem() {
        limelight = NetworkTableInstance.getDefault().getTable("limelight");
        configureLimelight();
    }

    private void configureLimelight() {
        limelight
        .getEntry("camera_robotspace_set")
        .setDoubleArray(VisionConstants.LIMELIGHT_POSE);
    }

}
