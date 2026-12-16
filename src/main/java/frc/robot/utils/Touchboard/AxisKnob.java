// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.utils.Touchboard;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;
import org.wpilib.command3.Mechanism;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;

import java.util.function.Supplier;

public class AxisKnob implements Mechanism {
  /** Creates a new AxisKnob. */
  public double value = 0;
  double prev = 0;
  String topic;

  private final LoggedNetworkNumber input;

  Supplier<Command> passedCommand = () -> Command.noRequirements(c -> {}).named("Do nothing");

  public AxisKnob(String topic) {
    getRegisteredScheduler().addPeriodic(this::periodic);
    input = new LoggedNetworkNumber("/touchboard/" + topic, 0);
    this.topic = topic;
  }

  public void setCommand(Supplier<Command> newCom) {
    passedCommand = newCom;
  }

  public double getValue() {
    return input.get();
  }

  public void periodic() {
    value = input.get();

    if (value != prev) {
      prev = value;
      Scheduler.getDefault().schedule(passedCommand.get());

    }
    // This method will be called once per scheduler run
  }
}
