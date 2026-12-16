package frc.robot.commands;

import java.util.Set;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import com.ctre.phoenix6.Orchestra;
import com.ctre.phoenix6.hardware.ParentDevice;

import org.wpilib.command3.Command;
import frc.robot.Constants;
import frc.robot.RobotContainer;

import java.util.ArrayList;
import java.util.List;

public class OrchestraC implements Command {
	private final Set<Mechanism> requirements;

	@Override
	public String name() { return "OrchestraC"; }

	@Override
	public Set<Mechanism> requirements() { return requirements; }

	@Override
	public void run(Coroutine c) {
		orchestra.stop();
		orchestra.play();
		c.waitUntil(() -> !orchestra.isPlaying());
	}

	private Orchestra orchestra;
	private String filename;

	public OrchestraC(String fileName) {
		List<ParentDevice> allDevices = new ArrayList<>();
		allDevices.addAll(RobotContainer.getOrchestraDevices());

		orchestra = new Orchestra();
		boolean flip =false;
		for (ParentDevice device : allDevices){
			if (flip){
				orchestra.addInstrument(device,1);
			}else{
				orchestra.addInstrument(device,0);
			}
			flip = !flip;
		}
		this.filename = fileName;
		if (Constants.currentMode == Constants.Mode.SIM) {
			System.out.println(orchestra
					.loadMusic("src/main/deploy/orchestra/" + fileName + ".chrp"));
		} else {
			System.out
					.println(orchestra.loadMusic("orchestra/" + fileName + ".chrp"));
		}
		requirements = Set.of(RobotContainer.getAllSubsystems()); //add all orchestra groups!
	}

	@Override
	public void onExit() {
		orchestra.stop();
	}
}
