package frc.robot.utils.selfCheck.drive;

import java.util.concurrent.ConcurrentLinkedQueue;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.CANBus.CANBusStatus;

import frc.robot.utils.selfCheck.SelfChecking;
import frc.robot.utils.selfCheck.SubsystemFault;
public class SelfCheckingCANBus implements SelfChecking {
	private final CANBus bus;

	public SelfCheckingCANBus(CANBus bus) {
		this.bus = bus;
	}
	@Override
	public ConcurrentLinkedQueue<SubsystemFault> checkForFaults() {
		ConcurrentLinkedQueue<SubsystemFault> hardwareFaultList = new ConcurrentLinkedQueue<>();
		CANBusStatus busStatus = bus.getStatus();
		String label = bus.getName();
		if (!bus.isNetworkFD()){
			hardwareFaultList.add(new SubsystemFault(label + " is not CAN FD"));
		}
		if (busStatus.Status == StatusCode.InvalidNetwork){
			hardwareFaultList.add(new SubsystemFault(label + " is an invalid network"));
		}
		if (busStatus.BusUtilization >= .95) {
			hardwareFaultList.add(new SubsystemFault(label + " has high CAN utilization"));
		}
		if (busStatus.REC > 0){
			hardwareFaultList.add(new SubsystemFault("There are "+ busStatus.REC + " recieve error(s) ", true));
		}
		if (busStatus.TEC > 0){
			hardwareFaultList.add(new SubsystemFault("There are" + busStatus.TEC + " transmit error(s) ", true));
		}
		return hardwareFaultList;
	}
	@Override
	public CANBus getHardware() {
		return bus;
	}
}
