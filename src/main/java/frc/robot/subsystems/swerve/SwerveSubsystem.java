package frc.robot.subsystems.swerve;

import java.io.File;
import java.util.function.Supplier;

import com.team4198.lib.util.RobotInfo;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.FieldConstants;
import swervelib.SwerveDrive;
import swervelib.parser.SwerveParser;
import swervelib.telemetry.SwerveDriveTelemetry;
import swervelib.telemetry.SwerveDriveTelemetry.TelemetryVerbosity;

public class SwerveSubsystem extends SubsystemBase {

    private final SwerveDrive drive;
    
    public SwerveSubsystem() {

        SwerveDriveTelemetry.verbosity = TelemetryVerbosity.HIGH;

        try {
            drive = new SwerveParser(
                new File(
                    Filesystem.getDeployDirectory(), 
                    "swerve")
            ).createSwerveDrive(SwerveConstants.MAX_SPEED);
        } catch (Exception e) {
            throw new RuntimeException(e);
        }

        drive.getGyro().setOffset(new Rotation3d(0, 0, Math.PI / 2));
    }

    public SwerveDrive getDrive() {
        return drive;
    }

    public Command drive(Supplier<ChassisSpeeds> speeds) {
        return run(() -> drive.driveFieldOriented(speeds.get()));
    }

    public Command zeroGyroCommand() {
        return runOnce(
            drive::zeroGyro
        );
    }

    public Command entrench() {
        return run(
            drive::lockPose
        );
    }

    public double metersTo(Translation2d target) {
        return drive.getPose().getTranslation().getDistance(target);
    }

    public double metersToHub() {
        var hubTranslation = RobotInfo.isRedAlliance() 
            ? FieldConstants.RED_HUB_POSITION 
            : FieldConstants.BLUE_HUB_POSITION;

        return drive.getPose().getTranslation().getDistance(
            hubTranslation
        );
    }

    public void addVisionMeasurement(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs) {
        drive.addVisionMeasurement(pose, timestampSeconds, stdDevs);
    }


}
