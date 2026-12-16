package frc.robot.subsystems.simpleMechanisms.roller;

import org.wpilib.system.Timer;
import frc.robot.subsystems.SubsystemChecker;
import frc.robot.utils.selfCheck.SelfChecking;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;

public abstract class GenericRollerSystem<G extends GenericRollerSystem.Goal> extends SubsystemChecker {
  public enum Mode { VOLTAGE, TORQUE_CURRENT, ANGULAR_VELOCITY, SURFACE_VELOCITY, STOPPED }
  public enum Ownership { SCHEDULER, PARENT }
  public interface Goal {
    Mode mode();
    double value();
    default double reversalSeconds() { return 0; }
  }

  public interface VoltageGoal extends Goal {
    default Mode mode() { return Mode.VOLTAGE; }
    default double value() { return getVoltageSupplier().getAsDouble(); }
    DoubleSupplier getVoltageSupplier();
  }

  public abstract G getGoal();

  private final String name;
  private final GenericRollerSystemIO io;
  protected final GenericRollerSystemIOInputsAutoLogged inputs = new GenericRollerSystemIOInputsAutoLogged();
  protected final Timer stateTimer = new Timer();
  private G lastGoal;

  public GenericRollerSystem(String name, GenericRollerSystemIO io) {
    this(name, io, Ownership.SCHEDULER, null, 0, 0);
  }

  private final RollerProtection protection;
  private final double radius, freeSpeed;
  private boolean faulted;

  public GenericRollerSystem(String name, GenericRollerSystemIO io, Ownership ownership,
      RollerProtection protection, double radius, double freeSpeed) {
    super(name);
    this.protection = protection;
    this.radius = radius;
    this.freeSpeed = freeSpeed;
    if (ownership == Ownership.PARENT)
      org.wpilib.command2.CommandScheduler.getInstance().unregisterSubsystem(this);
    this.name = name;
    this.io = io;

    stateTimer.start();
    registerSelfCheckHardware();
  }

  protected void subsystemPeriodic() {
    io.updateInputs(inputs);
    Logger.processInputs(name, inputs);

    G goal = getGoal();
    if (goal != lastGoal) {
      stateTimer.restart();
      if (protection != null && !faulted) protection.reset();
      lastGoal = goal;
    }
    Logger.recordOutput("Rollers/" + name + "Goal", goal.toString());
    double requested = goal.value();
    double period = goal.reversalSeconds();
    Logger.recordOutput(name + "/Requested", requested);
    Logger.recordOutput(name + "/Mode", goal.mode().name());
    Logger.recordOutput(name + "/GoalSeconds", stateTimer.get());
    if (!org.wpilib.driverstation.RobotState.isEnabled()) {
      Logger.recordOutput(name + "/Applied", 0.0);
      faulted = false;
      if (protection != null) protection.reset();
      stateTimer.restart();
      io.stop();
      return;
    }
    if (!inputs.connected || !Double.isFinite(inputs.supplyCurrentAmps + inputs.torqueCurrentAmps + inputs.velocityRadsPerSec)
        || !Double.isFinite(requested) || !Double.isFinite(period) || period < 0) {
      fault("Invalid roller input");
      return;
    }
    double demand = requested;
    if (period > 0 && stateTimer.get() % (period * 2) >= period) demand = -demand;
    if (protection != null && demand != 0 && goal.mode() != Mode.STOPPED) {
      demand *= protection.scale(stateTimer.get(), inputs.supplyCurrentAmps, inputs.torqueCurrentAmps, inputs.velocityRadsPerSec);
      Logger.recordOutput(name + "/Protection", protection.phase().name());
      Logger.recordOutput(name + "/Attempts", protection.attempts());
      if (protection.phase() == RollerProtection.Phase.FAULT) fault("Roller recovery exhausted");
    } else if (protection != null && !faulted) protection.reset();
    if (faulted || goal.mode() == Mode.STOPPED) demand = 0;
    Logger.recordOutput(name + "/Applied", demand);
    if (demand == 0) {
      io.stop();
      return;
    }
    switch (goal.mode()) {
      case VOLTAGE -> io.runVolts(Math.clamp(demand, -12, 12));
      case TORQUE_CURRENT -> {
        if (io.supportsCurrent()) io.runCurrent(demand);
        else fault("Torque current unsupported");
      }
      case ANGULAR_VELOCITY, SURFACE_VELOCITY -> {
        double omega = goal.mode() == Mode.ANGULAR_VELOCITY ? demand : demand / radius;
        if (!Double.isFinite(omega) || (goal.mode() == Mode.SURFACE_VELOCITY && !(radius > 0))) fault("Invalid roller radius");
        else if (io.supportsVelocity()) io.runVelocity(omega);
        else if (freeSpeed > 0) io.runVolts(Math.clamp(12 * omega / freeSpeed, -12, 12));
        else fault("No velocity feedback or fallback configured");
      }
      case STOPPED -> io.stop();
    }
  }

  private void fault(String reason) {
    Logger.recordOutput(name + "/Applied", 0.0);
    io.stop();
    if (!faulted) addFault(name + ": " + reason, false, true);
    faulted = true;
  }

  public boolean isConnected() { return inputs.connected; }
  public double getRadians() { return inputs.positionRads; }
  public double getTorqueCurrent() { return inputs.torqueCurrentAmps; }
  public List<SelfChecking> getHardware() { return io.getSelfCheckingHardware(); }

  public HashMap<String, Double> getTemps() {
    HashMap<String, Double> tempMap = new HashMap<>();
    tempMap.put(inputs.name, inputs.tempCelsius);
    return tempMap;
  }
  public double getAppliedVolts(){
    return inputs.appliedVoltage;
  }
  public String getName(){
    return name;
  }
  private void registerSelfCheckHardware() {
    super.registerAllHardware(io.getSelfCheckingHardware());
  }

  @Override
  public List<ParentDevice> getOrchestraDevices() {
    List<ParentDevice> orchestra = new ArrayList<>();
    List<SelfChecking> hardware = io.getSelfCheckingHardware();
    for (SelfChecking motor : hardware) {
      if (motor.getHardware() instanceof TalonFX) {
        orchestra.add((TalonFX) motor.getHardware());
      }
    }
    return orchestra;
  }

  @Override
  public double getCurrent() {
    return inputs.supplyCurrentAmps;
  }

  @Override
  public void setCurrentLimit(int amps) {
    io.setCurrentLimit(amps);
  }
}
