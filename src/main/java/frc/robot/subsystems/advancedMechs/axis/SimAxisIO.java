package frc.robot.subsystems.advancedMechs.axis;

import frc.robot.utils.SimValidation;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;

public final class SimAxisIO implements AxisIO {
    private final DCMotorSim sim;
    private final DCMotor motor;
    private final double ratio, min, max;
    private double volts, offset;

    public SimAxisIO(DCMotor motor, double ratio, double inertia, double min, double max) {
        this.motor = motor;
        this.ratio = SimValidation.positive("axis reduction", ratio);
        this.min = min;
        this.max = max;
        if (!(min < max)) throw new IllegalArgumentException("Invalid axis range");
        SimValidation.positive("axis inertia", inertia);
        sim = new DCMotorSim(Models.singleJointedArmFromPhysicalConstants(motor, inertia, ratio), motor);
        sim.setState(Math.clamp(0.0, min, max), 0);
    }

    public void read(AxisInputs in) {
        if (!RobotState.isEnabled()) stop();
        sim.setInputVoltage(volts);
        sim.update(.02);
        double angle = sim.getAngularPosition();
        if (angle < min || angle > max) sim.setState(Math.clamp(angle, min, max), 0);
        in.position = sim.getAngularPosition() + offset;
        in.velocity = sim.getAngularVelocity();
        in.connected = in.referenceConnected = true;
        in.reference = sim.getAngularPosition() <= min + .001;
        in.volts = volts;
        in.torqueAmps = motor.getCurrent(in.velocity * ratio, volts);
        in.supplyAmps = Math.abs(in.torqueAmps * volts / 12);
    }

    public void voltage(double value) { volts = Math.clamp(value, -12, 12); }
    public boolean seed(double radians) {
        offset = radians - sim.getAngularPosition();
        return true;
    }
}
