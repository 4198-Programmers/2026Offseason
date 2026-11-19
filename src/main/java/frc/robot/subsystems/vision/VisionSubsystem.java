package frc.robot.subsystems.vision;

import java.util.function.Supplier;

import com.team4198.lib.vision.LimelightHelpers;
import com.team4198.lib.vision.LimelightHelpers.PoseEstimate;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class VisionSubsystem extends SubsystemBase {

    public interface VisionConsumer {
        void accept(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs);
    }
    
    private static final String LL = "limelight";

    private final VisionConsumer consumer;
    private final Supplier<Pose2d> poseSupplier;

    public VisionSubsystem(VisionConsumer consumer, Supplier<Pose2d> poseSupplier) {

        this.consumer = consumer;
        this.poseSupplier = poseSupplier;

        

    }

    @Override
    public void periodic() {
        Pose2d odometry = poseSupplier.get();

        LimelightHelpers.SetRobotOrientation(
            LL, odometry.getRotation().getDegrees(), 0, 0, 0, 0, 0
        );

        PoseEstimate poseEstimate = LimelightHelpers.getBotPoseEstimate_wpiBlue(LL);


        if (poseEstimate == null || poseEstimate.tagCount == 0 || poseEstimate.avgTagDist > 4.0 || poseEstimate.tagCount > 1) return;

        // TODO: Tune coefficient
        double xyStd = 0.05 * poseEstimate.avgTagDist * poseEstimate.avgTagDist / poseEstimate.tagCount;

        consumer.accept(
            new Pose2d(
                poseEstimate.pose.getTranslation(), 
                odometry.getRotation()
            ), 
            poseEstimate.timestampSeconds, 
            VecBuilder.fill(xyStd, xyStd, Double.MAX_VALUE)
        );
    }
}