package frc.robot.subsystems.simpleMechanisms.roller;

import java.util.ArrayList;
import java.util.List;

import org.littletonrobotics.junction.AutoLog;

import frc.robot.utils.selfCheck.SelfChecking;

public interface GenericRollerSystemIO {
  @AutoLog
  abstract class GenericRollerSystemIOInputs {
    public boolean connected = true;
    public double positionRads = 0.0;
    public double velocityRadsPerSec = 0.0;
    public double appliedVoltage = 0.0;
    public double supplyCurrentAmps = 0.0;
    public double torqueCurrentAmps = 0.0;
    public double tempCelsius = 0.0;
    public String name = "";
  }

  default void updateInputs(GenericRollerSystemIOInputs inputs) {
  }

  /** Run feeder at volts */
  default void runVolts(double volts) {
  }

  default boolean supportsCurrent() { return false; }
  default boolean supportsVelocity() { return false; }
  default void runCurrent(double amps) { throw new UnsupportedOperationException("Torque current unavailable"); }
  default void runVelocity(double radPerSec) { throw new UnsupportedOperationException("Velocity unavailable"); }

  default void setCurrentLimit(double amps) {
  }

  /** Stop feeder */
  default void stop() {
    runVolts(0);
  }

  /**
   * Get a list of the SelfChecking interface for all hardware in that
   * implementation
   */
  public default List<SelfChecking> getSelfCheckingHardware() {
    return new ArrayList<SelfChecking>();
  }
}
