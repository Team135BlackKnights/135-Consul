package frc.robot.subsystems.solenoid;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Mechanism;
import frc.robot.utils.solenoid.SolenoidConstants;
import org.wpilib.hardware.pneumatic.Solenoid;
import org.wpilib.system.Timer;
import org.wpilib.hardware.pneumatic.DoubleSolenoid.Value;
import org.wpilib.hardware.pneumatic.DoubleSolenoid;
import org.wpilib.hardware.pneumatic.PneumaticsModuleType;

public class SolenoidS implements Mechanism { //nothing to check
	public static Solenoid singleSolenoid;
	public static DoubleSolenoid doubleSolenoid;
	public static double oscillationTime = .1;
	public static boolean pulseDouble,pulseSingle;
	private double lastSingle =0,lastDouble =0;

	/**
	 * Creates a new subsystem to handle solenoid sims. Holds example for a
	 * single-action and a double-action solenoid. Also works in sim
	 */
	public SolenoidS() {
		getRegisteredScheduler().addPeriodic(this::periodic);
		singleSolenoid = new Solenoid(frc.robot.utils.drive.DriveConstants.pneumaticHubPort, PneumaticsModuleType.REV_PH,
				SolenoidConstants.singleActingSolenoidChannel);
		doubleSolenoid = new DoubleSolenoid(frc.robot.utils.drive.DriveConstants.pneumaticHubPort, PneumaticsModuleType.REV_PH,
				SolenoidConstants.doubleActingSolenoidChannelForward,
				SolenoidConstants.doubleActingSolenoidChannelBackward);
		singleSolenoid.setPulseDuration(oscillationTime);
	}
	/**
	 * Sets the state of the single solenoid
	 * @param on whether it is on or off (off is false)
	 */
	public static void setSingleSolenoid(boolean on){
		singleSolenoid.set(on);
	}
	public static void setSingleSolenoidOscillation(){
		pulseSingle = true;
	}
	/**
	 * @return the state of the single solenoid as a value (literally read the line above goober)
	 */
	public static boolean getSingleSolenoid(){
		return singleSolenoid.get();
	}
	/**
	 * Set the state of the double solenoid
	 * @param state the desired state of the double solenoid (Value.kForward, Value.kReverse, Value.kOff)
	 */
	public static void setDoubleSolenoid(DoubleSolenoid.Value state){
		doubleSolenoid.set(state);
	}
	public static void setDoubleSolenoidOscillation(){
		pulseDouble = true;
	}
	/**
	 *
	 * @return the value of the solenoid (Either Value.kFoward, Value.kReverse, Value.kOff)
	 */
	public static DoubleSolenoid.Value getDoubleSolenoidState(){
		return doubleSolenoid.get();
	}
	public void goToValue(double heightInTime,boolean isDouble){
		Scheduler.getDefault().schedule(moveFor(heightInTime, isDouble));
	}

	public Command moveFor(double seconds, boolean isDouble) {
		if (!Double.isFinite(seconds) || seconds < 0) throw new IllegalArgumentException("Invalid duration");
		return run(c -> {
			if (isDouble) {
				pulseDouble = false;
				doubleSolenoid.set(Value.FORWARD);
			} else {
				pulseSingle = false;
				singleSolenoid.set(true);
			}
			c.wait(org.wpilib.units.Units.Seconds.of(seconds));
			if (isDouble) pulseDouble = true;
			else pulseSingle = true;
		}).whenCanceled(this::stopPulses).named("Timed solenoid");
	}

	private void stopPulses() {
		pulseSingle = pulseDouble = false;
		doubleSolenoid.set(Value.OFF);
		singleSolenoid.set(false);
	}
	public void stopSinglePulse(){
		pulseSingle = false;
	}
	public void stopDoublePulse(){
		pulseDouble = false;
	}
    private final frc.robot.utils.LoopProfile profile = new frc.robot.utils.LoopProfile();

    public void periodic() {
        long start = System.nanoTime();
        try {
            updatePulses();
        } finally {
            profile.sample(getName(), start);
        }
    }

    private void updatePulses() {
		if (org.wpilib.driverstation.RobotState.isDisabled()) {
			stopPulses();
			return;
		}
		double currentTime = Timer.getTimestamp();
		if (currentTime - lastSingle > oscillationTime && pulseSingle){
			lastSingle = currentTime;
			singleSolenoid.startPulse();
		}
		if (currentTime - lastDouble > oscillationTime && pulseDouble){
			lastDouble = currentTime;
			doubleSolenoid.toggle();
		}
	}
}
