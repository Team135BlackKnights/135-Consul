// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.utils.Touchboard;
import org.littletonrobotics.junction.networktables.LoggedNetworkString;
import org.wpilib.command3.Mechanism;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;

import java.util.function.Supplier;

public class Dropdown implements Mechanism {
  public String value = "";
  String prev = "";

  String topic;

  private final LoggedNetworkString input;

  Supplier<Command> passedCommand = () -> Command.noRequirements(c -> {}).named("Do nothing");

  public Dropdown(String topic) {
    getRegisteredScheduler().addPeriodic(this::periodic);
    input = new LoggedNetworkString("/touchboard/" + topic, "");
    this.topic = topic;
  }

  public void setCommand(Supplier<Command> newCom) {
    passedCommand = newCom;
  }

  public String getValue() {
    return input.get();
  }

  public void periodic() {
    value = input.get();

    if (!value.equals(prev)) {
      prev = value;
      Scheduler.getDefault().schedule(passedCommand.get());
    }
    // This method will be called once per scheduler run
  }
}
