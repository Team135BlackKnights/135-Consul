package frc.robot.commands.servos;
import java.util.Set;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Command;
import org.wpilib.networktables.NetworkTableInstance;
import frc.robot.subsystems.servos.ServoS;
import frc.robot.utils.servos.ServoConstantContainer.ServoNames;
public class ServoC implements Command{
	private final Set<Mechanism> requirements;

	@Override
	public String name() { return "ServoC"; }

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

	private ServoS servoS;
	public ServoC(ServoS servoS){
		this.servoS = servoS;
		requirements = Set.of(this.servoS);
	}
	private void reset(){

	}
	private void update(){

		//servoS.setServoDegrees(-110, ServoNames.leftServo);
		//servoS.setServoDegrees(45, ServoNames.rightServo);
		//servoS.setServoPercent(1); //go to 90
		NetworkTableInstance.getDefault().getTable("SmartDashboard").getEntry("current pos LEFT").setDouble(servoS.getServoDegrees(ServoNames.leftServo));
		NetworkTableInstance.getDefault().getTable("SmartDashboard").getEntry("current pos RIGHT").setDouble(servoS.getServoDegrees(ServoNames.rightServo));
	}
	@Override
	public void onExit(){

	}

}
