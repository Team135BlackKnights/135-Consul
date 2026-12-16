// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.utils.Touchboard;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Mechanism;

public class DoubleActionButton implements Mechanism {

  private final LoggedNetworkBoolean input;
  private boolean closed;

  String buttonName;
  boolean prev = false;

  Command executed;
  Command Finished;

  public DoubleActionButton(String buttonName, Command executed, Command Finished) {
    getRegisteredScheduler().addPeriodic(this::periodic);
    input = new LoggedNetworkBoolean("/touchboard/" + buttonName, false);
    this.Finished = Finished;
    this.executed = executed;
  }

  public boolean getValue() {
    return input.get();
  }

  public void periodic() {
    if (closed) return;
    boolean value = input.get();

    if (value) {
      Scheduler.getDefault().schedule(executed);

    }else{
      Scheduler.getDefault().cancel(executed);
    }

    if(!value && prev != value){
      Scheduler.getDefault().schedule(Finished);
    }
    prev = value;
  }

  public void close() {
    closed = true;
    Scheduler.getDefault().cancel(executed);
  }
}
