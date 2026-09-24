package frc.robot.subsystems;


import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class TankSubsystem extends SubsystemBase {

    private DifferentialDrive tankDrive;

    private double xSpeed;
    private double zRotation;

    private SparkMaxConfig backLeftConfig;
    private SparkMaxConfig backRightConfig;

    private SparkMax frontLeftMotor = new SparkMax(Constants.FRONT_LEFT_ID, MotorType.kBrushless);
    private SparkMax frontRightMotor = new SparkMax(Constants.FRONT_RIGHT_ID, MotorType.kBrushless);
    private SparkMax backLeftMotor = new SparkMax(Constants.BACK_LEFT_ID, MotorType.kBrushless);
    private SparkMax backRightMotor = new SparkMax(Constants.BACK_RIGHT_ID, MotorType.kBrushless);


    public TankSubsystem() {
        tankDrive = new DifferentialDrive(frontLeftMotor, frontRightMotor);

        ConfigureMotors();
        ApplyConfig();
    }

    public void ConfigureMotors(){
        backRightConfig.follow(Constants.FRONT_RIGHT_ID);
        backLeftConfig.follow(Constants.FRONT_LEFT_ID);
    }

    public void ApplyConfig(){
        backRightMotor.configure(backRightConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        backLeftMotor.configure(backLeftConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    public void TankDrive(double xSpeed, double zRotation) {
        tankDrive.arcadeDrive(xSpeed, zRotation);
    }
    
}
