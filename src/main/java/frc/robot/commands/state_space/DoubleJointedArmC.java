package frc.robot.commands.state_space;

import org.wpilib.command2.Command;
import org.wpilib.command2.InstantCommand;
import frc.robot.subsystems.state_space.DoubleJointedArm.DoubleJointedArmS;
import frc.robot.utils.state_space.StateSpaceConstants;

public class DoubleJointedArmC extends Command {
	private final DoubleJointedArmS armS;

	public DoubleJointedArmC(DoubleJointedArmS armS) {
		this.armS = armS;
		addRequirements(armS);
	}

	@Override
	public void initialize() {
// DEPRECATED: 		StateSpaceConstants.Controls.gotoUpRight
// DEPRECATED: 				.onTrue(new InstantCommand(() -> armS.setDoubleJointedArm(StateSpaceConstants.DoubleJointedArm.macroTopRight)));
// DEPRECATED: 		StateSpaceConstants.Controls.gotoUpLeft
// DEPRECATED: 						.onTrue(new InstantCommand(() -> armS.setDoubleJointedArm(StateSpaceConstants.DoubleJointedArm.macroTopLeft)));
	}

	@Override
	public void execute() {

	}
}
