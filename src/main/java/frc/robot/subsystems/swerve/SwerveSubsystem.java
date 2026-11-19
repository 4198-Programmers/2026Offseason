package frc.robot.subsystems.swerve;

import java.io.File;
import java.util.function.Supplier;

import com.team4198.lib.util.RobotInfo;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import swervelib.SwerveDrive;
import swervelib.parser.SwerveParser;
import swervelib.telemetry.SwerveDriveTelemetry;
import swervelib.telemetry.SwerveDriveTelemetry.TelemetryVerbosity;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathfindingCommand;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;


public class SwerveSubsystem extends SubsystemBase {

    private final SwerveDrive drive;
    
    public SwerveSubsystem() {

        SwerveDriveTelemetry.verbosity = TelemetryVerbosity.HIGH;

        try {
            drive = new SwerveParser(
                new File(
                    Filesystem.getDeployDirectory(), 
                    "swerve")
            ).createSwerveDrive(SwerveConstants.MAX_SPEED, new Pose2d(new Translation2d(4.44, 0.634), new Rotation2d()));
        } catch (Exception e) {
            throw new RuntimeException(e);
        }

        drive.getGyro().setOffset(new Rotation3d(0, 0, Math.PI / 2));
    }

    public SwerveDrive getDrive() {
        return drive;
    }

    public Pose2d getPose() {
        return drive.getPose();
    }

    public Command drive(Supplier<ChassisSpeeds> speeds) {
        return run(() -> drive.driveFieldOriented(speeds.get()));
    }

    public Command zeroGyroCommand() {
        return runOnce(
            () -> {
                if (RobotInfo.isBlueAlliance()) {
                    drive.zeroGyro();
                } else {
                    drive.zeroGyro();
                    drive.resetOdometry(new Pose2d(getPose().getTranslation(), Rotation2d.fromDegrees(180)));
                }
            }
        );
    }

    public Command entrench() {
        return run(
            drive::lockPose
        );
    }

    public double getDistMetersTo(Translation2d target) {
        return drive.getPose().getTranslation().getDistance(target);
    }

    public void addVisionMeasurement(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs) {
        drive.addVisionMeasurement(pose, timestampSeconds, stdDevs);
    }

    public void setupPathPlanner() {
    // Load the RobotConfig from the GUI settings. You should probably
    // store this in your Constants file
    RobotConfig config;
    try {
      config = RobotConfig.fromGUISettings();

      final boolean enableFeedforward = false;
      // Configure AutoBuilder last
      AutoBuilder.configure(
          drive::getPose,
          // Robot pose supplier
          drive::resetOdometry,
          // Method to reset odometry (will be called if your auto has a starting pose)
          drive::getRobotVelocity,
          // ChassisSpeeds supplier. MUST BE ROBOT RELATIVE
          (speedsRobotRelative, moduleFeedForwards) -> {
            if (enableFeedforward) {
              drive.drive(
                  speedsRobotRelative,
                  drive.kinematics.toSwerveModuleStates(speedsRobotRelative),
                  moduleFeedForwards.linearForces());
            } else {
              drive.setChassisSpeeds(speedsRobotRelative);
            }
          },
          // Method that will drive the robot given ROBOT RELATIVE ChassisSpeeds. Also
          // optionally outputs individual module feedforwards
          new PPHolonomicDriveController(
              // PPHolonomicController is the built in path following controller for holonomic
              // drive trains
              new PIDConstants(3.0, 0.0, 0.0),
              // Translation PID constants
              new PIDConstants(5.0, 0.0, 0.0)
            // Rotation PID constants
          ),
          config,
          // The robot configuration
          () -> {
            // Boolean supplier that controls when the path will be mirrored for the red
            // alliance
            // This will flip the path being followed to the red side of the field.
            // THE ORIGIN WILL REMAIN ON THE BLUE SIDE

            var alliance = DriverStation.getAlliance();
            if (alliance.isPresent()) {
              return alliance.get() == DriverStation.Alliance.Red;
            }
            return false;
          },
          this
      // Reference to this subsystem to set requirements
      );

    } catch (Exception e) {
      // Handle exception as needed
      e.printStackTrace();
    }

    // Preload PathPlanner Path finding
    // IF USING CUSTOM PATHFINDER ADD BEFORE THIS LINE
    PathfindingCommand.warmupCommand().schedule();
  }


}
