package frc.robot.subsystems.simpleMechanisms.roller;

import java.util.ArrayList;
import java.util.List;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import org.wpilib.math.util.Units;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;
import frc.robot.utils.selfCheck.SelfChecking;
import frc.robot.utils.selfCheck.drive.SelfCheckingTalonFX;

/**
 * Generic roller IO implementation for a roller or series of rollers using a
 * Kraken.
 */
public abstract class GenericRollerSystemIOKrakenFOC implements GenericRollerSystemIO {
  private final TalonFX talon;
  private final TalonFXConfiguration config = new TalonFXConfiguration();
  private final com.ctre.phoenix6.controls.TorqueCurrentFOC torque = new com.ctre.phoenix6.controls.TorqueCurrentFOC(0);
  private final com.ctre.phoenix6.controls.VelocityVoltage speed = new com.ctre.phoenix6.controls.VelocityVoltage(0);

  public boolean supportsCurrent() { return true; }
  public boolean supportsVelocity() { return true; }
  public void runCurrent(double amps) { talon.setControl(torque.withOutput(amps)); }
  public void runVelocity(double radians) { talon.setControl(speed.withVelocity(radians * reduction / (2 * Math.PI))); }

  private final StatusSignal<Angle> position;
  private final StatusSignal<AngularVelocity> velocity;
  private final StatusSignal<Voltage> appliedVoltage;
  private final StatusSignal<Current> supplyCurrent;
  private final StatusSignal<Current> torqueCurrent;
  private final StatusSignal<Temperature> tempCelsius;

  // Single shot for voltage mode, robot loop will call continuously
  private final VoltageOut voltageOut = new VoltageOut(0.0).withEnableFOC(true).withUpdateFreqHz(0);
  private final NeutralOut neutralOut = new NeutralOut();

  private final double reduction;
  private final String name;

  public GenericRollerSystemIOKrakenFOC(
      int id, CANBus bus, String name, int currentLimitAmps, boolean invert, boolean brake, double reduction) {
    this.reduction = reduction;
    this.name = name;
    talon = new TalonFX(id, bus);


    config.MotorOutput.Inverted = invert ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    config.MotorOutput.NeutralMode = brake ? NeutralModeValue.Brake : NeutralModeValue.Coast;
    config.CurrentLimits.SupplyCurrentLimit = currentLimitAmps;
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.Slot0.kP = .098;
    config.Slot0.kV = .115;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.StatorCurrentLimit = currentLimitAmps;
    config.TorqueCurrent.PeakForwardTorqueCurrent = currentLimitAmps;
    config.TorqueCurrent.PeakReverseTorqueCurrent = -currentLimitAmps;
    talon.getConfigurator().apply(config);

    position = talon.getPosition();
    velocity = talon.getVelocity();
    appliedVoltage = talon.getMotorVoltage();
    supplyCurrent = talon.getSupplyCurrent();
    torqueCurrent = talon.getTorqueCurrent();
    tempCelsius = talon.getDeviceTemp();
    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0, position, velocity, appliedVoltage, supplyCurrent, torqueCurrent, tempCelsius);

    talon.optimizeBusUtilization(0, 1.0);
  }

  @Override
  public void updateInputs(GenericRollerSystemIOInputs inputs) {
    inputs.name = name;
    inputs.connected = BaseStatusSignal.refreshAll(
        position, velocity, appliedVoltage, supplyCurrent, torqueCurrent, tempCelsius)
        .isOK();
    inputs.positionRads = Units.rotationsToRadians(position.getValueAsDouble()) / reduction;
    inputs.velocityRadsPerSec = Units.rotationsToRadians(velocity.getValueAsDouble()) / reduction;
    inputs.appliedVoltage = appliedVoltage.getValueAsDouble();
    inputs.supplyCurrentAmps = supplyCurrent.getValueAsDouble();
    inputs.torqueCurrentAmps = torqueCurrent.getValueAsDouble();
    inputs.tempCelsius = tempCelsius.getValueAsDouble();
  }

  @Override
  public void setCurrentLimit(double amps) {

    config.CurrentLimits.SupplyCurrentLimit = amps;
    config.CurrentLimits.StatorCurrentLimit = amps;
    config.TorqueCurrent.PeakForwardTorqueCurrent = amps;
    config.TorqueCurrent.PeakReverseTorqueCurrent = -amps;
    talon.getConfigurator().apply(config);
  }

  @Override
  public void runVolts(double volts) {
    talon.setControl(voltageOut.withOutput(volts));
  }

  @Override
  public void stop() {
    talon.setControl(neutralOut);
  }

  @Override
  public List<SelfChecking> getSelfCheckingHardware() {
    List<SelfChecking> hardware = new ArrayList<SelfChecking>();
    hardware.add(new SelfCheckingTalonFX(name, talon));
    return hardware;
  }
}
