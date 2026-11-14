// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.pathplanner.lib.auto.NamedCommands;

import frc.robot.subsystems.swerve.SwerveSubsystem;
import swervelib.SwerveInputStream;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.subsystems.accelerator.AcceleratorSubsystem;
import frc.robot.subsystems.door.DoorSubsystem;
import frc.robot.subsystems.intake.IntakeSubsystem;
import frc.robot.subsystems.launcher.LauncherSubsystem;
import frc.robot.subsystems.transfer.TransferSubsystem;
import frc.robot.subsystems.hood.HoodConstants;
import frc.robot.subsystems.hood.HoodSubsystem;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
	
  // The robot's subsystems are defined here...
  private final SwerveSubsystem swerve = new SwerveSubsystem();
  private final AcceleratorSubsystem accelerator = new AcceleratorSubsystem();
  private final IntakeSubsystem intake = new IntakeSubsystem();
  private final TransferSubsystem transfer = new TransferSubsystem();
  private final DoorSubsystem door = new DoorSubsystem();
  private final HoodSubsystem hood = new HoodSubsystem(swerve::metersToHub);
  private final LauncherSubsystem launcher = new LauncherSubsystem(swerve::metersToHub);

  // The robot's controllers are defined here...
  private final CommandXboxController driver = new CommandXboxController(0);
  private final CommandXboxController operator = new CommandXboxController(1);

  private final AutoSelector autoSelector;
  
  SwerveInputStream swerveInputSupplier = SwerveInputStream.of(
    swerve.getDrive(), 
    () -> Math.copySign(driver.getLeftY() * driver.getLeftY(), -driver.getLeftY()),
    () -> Math.copySign(driver.getLeftX() * driver.getLeftX(), -driver.getLeftX()))
    .withControllerRotationAxis(() -> driver.getRightX() / 1.5)
    .scaleTranslation(1.0)
    .allianceRelativeControl(true);
  

  public RobotContainer() {

    swerve.setDefaultCommand(swerve.drive(swerveInputSupplier));
    
    hood.setDefaultCommand(hood.setPct(() -> operator.getRightY() * HoodConstants.MANUAL_HOOD_SPEED));

	// ORDER MATTERS HERE ↓
	configurePathPlanner();
	swerve.setupPathPlanner();
	autoSelector = new AutoSelector();
	// ORDER MATTERS HERE ↑

    // Configure the trigger bindings
    configureBindings();
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary
   * predicate, or via the named factories in {@link
   * edu.wpi.first.wpilibj2.command.button.CommandGenericHID}'s subclasses for {@link
   * CommandXboxController Xbox}/{@link edu.wpi.first.wpilibj2.command.button.CommandPS4Controller
   * PS4} controllers or {@link edu.wpi.first.wpilibj2.command.button.CommandJoystick Flight
   * joysticks}.
   */
  private void configureBindings() {

    // Intake
    driver.rightTrigger().whileTrue(
      intake.in()
    );

    // Outtake
    driver.leftTrigger().whileTrue(
      intake.out()
    );

    // Entrench
    driver.a().whileTrue(
      swerve.entrench()
    );

    // Zero Gyro
    driver.y().onTrue(
      swerve.zeroGyroCommand()
    );

    // Open Door
    new Trigger(() -> operator.getLeftY() < 0).whileTrue(
      door.open()
    );

    // Close Door + Intake
    new Trigger(() -> operator.getLeftY() > 0).whileTrue(
      Commands.parallel(
        door.close(),
        intake.in()
      )
    );

    // Auto Launch + Auto Hood + Accelerator
    operator.rightTrigger().whileTrue(
      Commands.parallel(
        launcher.runWithInterpolation(),
        accelerator.in(),
        hood.runWithInterpolation()
      )
    );

    // Manual Launch + Auto Hood + Accelerator
    operator.leftTrigger().whileTrue(
      Commands.parallel(
        launcher.runDefault(),
        accelerator.in(),
        hood.goToDefaultPosition()
      )
    );

    // Reverse (Accelerator + Transfer)
    operator.leftBumper().whileTrue(
      Commands.parallel(
        accelerator.out(),
        transfer.out()
      )
    );

    // Transfer
    operator.rightBumper().whileTrue(
      transfer.in()
    );
  }

  private void configurePathPlanner() {
    NamedCommands.registerCommand("IntakeCommand", intake.in());

    NamedCommands.registerCommand("OpenDoorWithDelay",
      new WaitCommand(0.5).andThen(door.open()));
    NamedCommands.registerCommand("CloseDoorCommand", door.close());

    NamedCommands.registerCommand("TransferCommand",
      new WaitCommand(2).andThen(transfer.in()));
    NamedCommands.registerCommand("TransferCommandInstant", transfer.in());

    /* 
	 * TODO: no shooter / hub-aiming code exists yet. These are placeholders so the auto loads instead of crashing. Replace with real commands. 
	 */
    NamedCommands.registerCommand("ShooterCommand", Commands.none());
    NamedCommands.registerCommand("RotateToHubCommand", Commands.none());
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return autoSelector.getSelected();
  }
}
