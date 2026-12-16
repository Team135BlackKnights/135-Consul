package frc.robot.commands.state_space;

import java.util.Set;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Command;
import frc.robot.RobotContainer;
import frc.robot.subsystems.state_space.Elevator.ElevatorS;
import frc.robot.utils.state_space.StateSpaceConstants;

public class ElevatorC implements Command {
	private final Set<Mechanism> requirements;

	@Override
	public String name() { return "ElevatorC"; }

	@Override
	public Set<Mechanism> requirements() { return requirements; }

	@Override
	public void run(Coroutine c) {
		while (true) {
			update();
			c.yield();
		}
	}

	private final ElevatorS elevatorS;
	double elevatorPos =0;
	public ElevatorC(ElevatorS elevatorS) {
		this.elevatorS = elevatorS;
		requirements = Set.of(elevatorS);
	}

	private void update() {
		double elevatorSpeed = 0, desSpeed = -RobotContainer.operator.getLeftY();
		elevatorPos = elevatorS.getSetpoint();
		if (Math.abs(desSpeed) > StateSpaceConstants.Controls.kArmDeadband) {
			if (elevatorPos >= StateSpaceConstants.Elevator.maxPosition && desSpeed > 0) {
				elevatorPos = StateSpaceConstants.Elevator.maxPosition;
			} else if (elevatorPos <= StateSpaceConstants.Elevator.startingPosition
					&& desSpeed < 0) {
				elevatorPos = StateSpaceConstants.Elevator.startingPosition;
			} else {
				elevatorSpeed = desSpeed * StateSpaceConstants.Elevator.maxAcceleration
						* StateSpaceConstants.Controls.elevatorMoveSpeed;
				elevatorPos += (elevatorSpeed * .02); //add to our current position 20 MS of that accel
			}
		}
		if (elevatorSpeed == 0) {
			elevatorS.setState(elevatorS.createState(elevatorPos));
		} else {
			elevatorS.setState(elevatorS.createState(elevatorPos, elevatorSpeed));
		}
	}

	@Override
	public void onExit() { elevatorS.setState(elevatorS.createState(elevatorS.getSetpoint())); }
}