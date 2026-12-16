package frc.robot.commands.servos;
import org.wpilib.command2.Command;
import org.wpilib.networktables.NetworkTableInstance;
import frc.robot.subsystems.servos.ServoS;
import frc.robot.utils.servos.ServoConstantContainer.ServoNames;
public class ServoC extends Command{
	private ServoS servoS;
	public ServoC(ServoS servoS){
		this.servoS = servoS;
		addRequirements(this.servoS);
	}
	@Override
	public void initialize(){

	}
	@Override
	public void execute(){

		//servoS.setServoDegrees(-110, ServoNames.leftServo);
		//servoS.setServoDegrees(45, ServoNames.rightServo);
		//servoS.setServoPercent(1); //go to 90
		NetworkTableInstance.getDefault().getTable("SmartDashboard").getEntry("current pos LEFT").setDouble(servoS.getServoDegrees(ServoNames.leftServo));
		NetworkTableInstance.getDefault().getTable("SmartDashboard").getEntry("current pos RIGHT").setDouble(servoS.getServoDegrees(ServoNames.rightServo));
	}
	@Override
	public void end(boolean interrupted){

	}
	@Override
	public boolean isFinished() { return false; }

}
