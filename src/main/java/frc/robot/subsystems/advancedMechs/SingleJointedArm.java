package frc.robot.subsystems.advancedMechs;

import frc.robot.subsystems.advancedMechs.axis.*;
import org.wpilib.command3.Command;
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
        return run(c -> {
            holding = false;
            arm.home();
            c.waitUntil(() -> arm.state() != Axis.State.HOMING);
        }).whenExited(arm::stop).named("Home " + getName());
    }

    public Command moveTo(double radians) {
        if (!(radians >= arm.config.min() && radians <= arm.config.max())) throw new IllegalArgumentException("Outside arm range");
        return run(c -> {
            if (!arm.homed()) addFault("Arm requires calibration");
            else {
                holding = true;
                target = radians;
            }
        }).named("Move arm");
    }

    public boolean ready() { return holding && arm.atGoal(); }
    public void stop() { holding = false; arm.stop(); }

    protected void subsystemPeriodic() {
        if (!RobotState.isEnabled() || arm.state() == Axis.State.FAULT) holding = false;
        arm.update(target, holding);
    }
}
