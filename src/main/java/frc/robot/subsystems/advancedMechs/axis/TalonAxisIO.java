package frc.robot.subsystems.advancedMechs.axis;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import frc.robot.utils.SimValidation;
import frc.robot.utils.drive.DriveConstants;
import java.util.function.Supplier;
import java.util.Optional;

public final class TalonAxisIO implements AxisIO {
    private final TalonFX motor;
    private final VoltageOut demand = new VoltageOut(0);
    private final TalonFXConfiguration config = new TalonFXConfiguration();
    private final Supplier<Optional<Boolean>> reference;
    private final double ratio;
    private boolean configured;

    public TalonAxisIO(int id, double reduction, boolean inverted, int amps, Supplier<Optional<Boolean>> reference) {
        ratio = SimValidation.positive("axis reduction", reduction);
        this.reference = reference;
        motor = new TalonFX(id, DriveConstants.advancedBus);
        config.MotorOutput.Inverted = inverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
        currentLimit(amps);
    }

    public void currentLimit(int amps) {
        config.CurrentLimits.StatorCurrentLimit = SimValidation.positive("axis current limit", amps);
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        configured = motor.getConfigurator().apply(config).isOK();
    }

    public void read(AxisInputs in) {
        var pos = motor.getPosition();
        var vel = motor.getVelocity();
        var torque = motor.getTorqueCurrent();
        var supply = motor.getSupplyCurrent();
        var temp = motor.getDeviceTemp();
        var volts = motor.getMotorVoltage();
        in.connected = configured && BaseStatusSignal.refreshAll(pos, vel, torque, supply, temp, volts).isOK()
                && !motor.hasResetOccurred();
        in.position = pos.getValueAsDouble() * 2 * Math.PI / ratio;
        in.velocity = vel.getValueAsDouble() * 2 * Math.PI / ratio;
        in.torqueAmps = torque.getValueAsDouble();
        in.supplyAmps = supply.getValueAsDouble();
        in.temperature = temp.getValueAsDouble();
        in.volts = volts.getValueAsDouble();
        var sample = reference.get();
        in.referenceConnected = sample.isPresent();
        in.reference = sample.orElse(false);
    }

    public TalonFX motor() { return motor; }
    public void voltage(double volts) { motor.setControl(demand.withOutput(Math.clamp(volts, -12, 12))); }
    public void stop() { motor.stopMotor(); }
    public boolean seed(double radians) { return motor.setPosition(radians * ratio / (2 * Math.PI)).isOK(); }
}
