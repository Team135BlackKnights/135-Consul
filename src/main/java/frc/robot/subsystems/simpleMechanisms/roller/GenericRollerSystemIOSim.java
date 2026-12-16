package frc.robot.subsystems.simpleMechanisms.roller;

import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.driverstation.RobotState;
import org.wpilib.simulation.DCMotorSim;

public class GenericRollerSystemIOSim implements GenericRollerSystemIO {
  private final DCMotorSim sim;
  private final DCMotor model;
  private final double gearing;
  public boolean supportsCurrent() { return true; }
  public boolean supportsVelocity() { return true; }
  public void runCurrent(double amps) {
    runVolts(model.R * amps + sim.getAngularVelocity() * gearing / model.Kv);
  }
  public void runVelocity(double radPerSec) {
    runVolts(radPerSec * gearing / model.Kv + .098 * (radPerSec - sim.getAngularVelocity()) * gearing / (2 * Math.PI));
  }
  private double appliedVoltage = 0.0;

  public GenericRollerSystemIOSim(DCMotor motorModel, double reduction, double moi) {
    model = motorModel;
    gearing = frc.robot.utils.SimValidation.positive("roller reduction", reduction);
    frc.robot.utils.SimValidation.positive("roller inertia", moi);
    sim = new DCMotorSim(Models.singleJointedArmFromPhysicalConstants(motorModel, moi, reduction), motorModel, .1,
        .1);
  }

  @Override
  public void updateInputs(GenericRollerSystemIOInputs inputs) {
    if (!RobotState.isEnabled()) {
      runVolts(0.0);
    }

    sim.update(.02);
    inputs.positionRads = sim.getAngularPosition();
    inputs.velocityRadsPerSec = sim.getAngularVelocity();
    inputs.appliedVoltage = appliedVoltage;
    inputs.name = "SimRoller";
    inputs.torqueCurrentAmps = model.getCurrent(inputs.velocityRadsPerSec * gearing, appliedVoltage);
    inputs.supplyCurrentAmps = Math.abs(inputs.torqueCurrentAmps * appliedVoltage / 12);
  }

  @Override
  public void runVolts(double volts) {
    appliedVoltage = Math.max(-12.0, Math.min(12.0, volts));
    sim.setInputVoltage(appliedVoltage);
  }

  @Override
  public void stop() {
    runVolts(0.0);
  }
}
