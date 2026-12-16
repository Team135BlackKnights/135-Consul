package frc.robot.commands.state_space;

import java.util.Set;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Command;
import frc.robot.RobotContainer;
import frc.robot.subsystems.state_space.SingleJointedArm.SingleJointedArmS;
import frc.robot.utils.state_space.StateSpaceConstants;

public class SingleJointedArmC implements Command {
	private final Set<Mechanism> requirements;

	@Override
	public String name() { return "SingleJointedArmC"; }

	@Override
	public Set<Mechanism> requirements() { return requirements; }

	@Override
	public void run(Coroutine c) {
		while (true) {
			update();
			c.yield();
		}
	}

	private final SingleJointedArmS armS;
	double armPos = 0;
	public SingleJointedArmC(SingleJointedArmS armS) {
		this.armS = armS;
		requirements = Set.of(armS);
	}

	private void update() {
		double armSpeed = 0, desSpeed = -RobotContainer.operator.getRightY();
		armPos = armS.getSetpoint();
		if (Math.abs(desSpeed) > StateSpaceConstants.Controls.kArmDeadband) {
			if (armPos >= StateSpaceConstants.SingleJointedArm.maxPosition && desSpeed > 0) {
				armPos = StateSpaceConstants.SingleJointedArm.maxPosition;
			} else if (armPos <= StateSpaceConstants.SingleJointedArm.startingPosition
					&& desSpeed < 0) {
				armPos = StateSpaceConstants.SingleJointedArm.startingPosition;
			} else {
				armSpeed = desSpeed * StateSpaceConstants.SingleJointedArm.maxAcceleration
						* StateSpaceConstants.Controls.armMoveSpeed;
				armPos += (armSpeed * .02); //add to our current position 20 MS of that accel
			}
		}
		if (armSpeed == 0) {
			armS.setState(armS.createState(armPos));
		} else {
			armS.setState(armS.createState(armPos, armSpeed));
		}
	}

	@Override
	public void onExit() { armS.setState(armS.createState(armS.getSetpoint())); }
}