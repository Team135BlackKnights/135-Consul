package frc.robot.commands.state_space;

import java.util.Set;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Command;
import frc.robot.subsystems.state_space.DoubleJointedArm.DoubleJointedArmS;
import frc.robot.utils.state_space.StateSpaceConstants;

public class DoubleJointedArmC implements Command {
	private final Set<Mechanism> requirements;

	@Override
	public String name() { return "DoubleJointedArmC"; }

	@Override
	public Set<Mechanism> requirements() { return requirements; }

	@Override
	public void run(Coroutine c) {
		reset();
		while (true) {
			update();
			c.yield();
		}
	}

	private final DoubleJointedArmS armS;

	public DoubleJointedArmC(DoubleJointedArmS armS) {
		this.armS = armS;
		requirements = Set.of(armS);
	}

	private void reset() {
// DEPRECATED: 		StateSpaceConstants.Controls.gotoUpRight
// DEPRECATED: 				.onTrue(new InstantCommand(() -> armS.setDoubleJointedArm(StateSpaceConstants.DoubleJointedArm.macroTopRight)));
// DEPRECATED: 		StateSpaceConstants.Controls.gotoUpLeft
// DEPRECATED: 						.onTrue(new InstantCommand(() -> armS.setDoubleJointedArm(StateSpaceConstants.DoubleJointedArm.macroTopLeft)));
	}

	private void update() {

	}
}
