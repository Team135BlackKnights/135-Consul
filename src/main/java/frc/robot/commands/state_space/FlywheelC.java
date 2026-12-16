package frc.robot.commands.state_space;

import java.util.Set;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Command;
import frc.robot.RobotContainer;
import frc.robot.subsystems.state_space.Flywheel.FlywheelS;
import frc.robot.utils.state_space.StateSpaceConstants;

public class FlywheelC implements Command {
	private final Set<Mechanism> requirements;

	@Override
	public String name() { return "FlywheelC"; }

	@Override
	public Set<Mechanism> requirements() { return requirements; }

	@Override
	public void run(Coroutine c) {
		while (true) {
			update();
			c.yield();
		}
	}

	private final FlywheelS flywheelS;

	public FlywheelC(FlywheelS flywheelS) {
		this.flywheelS = flywheelS;
		requirements = Set.of(flywheelS);
	}

	private void update() {
		double trigger = RobotContainer.operator.getLeftTriggerAxis();
		flywheelS.setRPM(trigger > StateSpaceConstants.Controls.kDeadband
				? trigger * StateSpaceConstants.Flywheel.maxRPM : 0);
	}

	@Override
	public void onExit() { flywheelS.setRPM(0); }
}