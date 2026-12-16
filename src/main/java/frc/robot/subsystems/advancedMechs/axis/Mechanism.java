package frc.robot.subsystems.advancedMechs.axis;

import java.util.*;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import com.ctre.phoenix6.hardware.ParentDevice;
import frc.robot.subsystems.SubsystemChecker;

public abstract class Mechanism extends SubsystemChecker {
    private final Map<String, AxisIO> devices = new LinkedHashMap<>();

    protected Mechanism(String name) { super(name); }

    protected void track(String label, AxisIO io, AxisIO.AxisInputs inputs) {
        devices.put(label, io);
        readings.put(label, inputs);
        if (io.motor() != null) registerHardware(getName() + "/" + label, io.motor());
    }

    private final Map<String, AxisIO.AxisInputs> readings = new LinkedHashMap<>();

    public List<ParentDevice> getOrchestraDevices() {
        List<ParentDevice> motors = new ArrayList<>();
        for (var device : devices.values()) if (device.motor() != null) motors.add(device.motor());
        return motors;
    }

    public double getCurrent() {
        return readings.values().stream().mapToDouble(i -> i.supplyAmps).sum();
    }

    public HashMap<String, Double> getTemps() {
        HashMap<String, Double> temperatures = new HashMap<>();
        readings.forEach((key, value) -> temperatures.put(getName() + "/" + key, value.temperature));
        return temperatures;
    }

    public void setCurrentLimit(int amps) { devices.values().forEach(io -> io.currentLimit(amps)); }

    protected Command systemCheckCommand() {
        return Commands.runOnce(() -> readings.forEach((key, in) -> {
            if (!in.connected) addFault(getName() + "/" + key + " disconnected");
        }), this);
    }
}
