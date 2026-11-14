package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;

import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

public class AutoSelector {

	private final SendableChooser<Command> chooser = new SendableChooser<>();
	
    public AutoSelector() {

		chooser.setDefaultOption("Do Nothing", Commands.none());

		for (String name : AutoBuilder.getAllAutoNames()) {
			chooser.addOption(name, AutoBuilder.buildAuto(name));
		}

		SmartDashboard.putData("Auto Chooser", chooser);
  	}

	public void addAuto(String name, Command command) {
		chooser.addOption(name, command);
	}

	public Command getSelected() {
		return chooser.getSelected();
	}
}
