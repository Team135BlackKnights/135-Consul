package frc.robot.subsystems.advancedMechs;

import frc.robot.subsystems.advancedMechs.axis.*;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.driverstation.RobotState;

public final class SingleJointedArm extends Mechanism {
    private final Axis arm;
    private double target;
    private boolean holding;

    public SingleJointedArm(String name, Axis.Config config, AxisIO io) {
        super(name);
        arm = new Axis(name + "/Pivot", config, io);
        track("Pivot", io, arm.inputs);
    }

    public Command home() {
        return Commands.startEnd(() -> {
            holding = false;
            arm.home();
        }, arm::stop, this).until(() -> arm.state() != Axis.State.HOMING);
    }

    public Command moveTo(double radians) {
        if (!(radians >= arm.config.min() && radians <= arm.config.max())) throw new IllegalArgumentException("Outside arm range");
        return Commands.runOnce(() -> {
            if (!arm.homed()) addFault("Arm requires calibration");
            else {
                holding = true;
                target = radians;
            }
        }, this);
    }

    public boolean ready() { return holding && arm.atGoal(); }
    public void stop() { holding = false; arm.stop(); }

    protected void subsystemPeriodic() {
        if (!RobotState.isEnabled() || arm.state() == Axis.State.FAULT) holding = false;
        arm.update(target, holding);
    }
}
