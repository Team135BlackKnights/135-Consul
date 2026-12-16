// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.utils.Touchboard;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Mechanism;

import java.util.function.Supplier;

public class OneShotButton implements Mechanism {

  private final LoggedNetworkBoolean input;
  private boolean closed;

  String buttonName;
  boolean prev = false;

  Supplier<Command> executed = ()->Command.noRequirements(c -> {}).named("Do nothing");

  public OneShotButton(String buttonName, Supplier<Command> executed) {
    getRegisteredScheduler().addPeriodic(this::periodic);
    input = new LoggedNetworkBoolean("/touchboard/" + buttonName, false);
    this.executed=executed;
  }

  public boolean getValue() {
    return input.get();
  }

  public void periodic() {
    if (closed) return;
    boolean value = input.get();

    if (value != prev && value == true) {
      //ensures it dosent accidentally get executed twice from packet loss or network lag
      Scheduler.getDefault().schedule(executed.get());
      input.set(false);
    }
    prev = value;
  }

  public void close() {
    closed = true;
  }
}
