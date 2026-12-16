package frc.robot.subsystems.simpleMechanisms.roller.ExampleIntake;

import java.util.function.DoubleSupplier;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import frc.robot.utils.LoggableTunedNumber;
import frc.robot.Constants;
import frc.robot.subsystems.simpleMechanisms.roller.RollerProtection;
import frc.robot.subsystems.simpleMechanisms.roller.GenericRollerSystem;

public class Intake extends GenericRollerSystem<Intake.Goal> {
    public enum Goal implements GenericRollerSystem.VoltageGoal {
        IDLING(() -> 0),
        INTAKING(new LoggableTunedNumber("Intake/IntakingVoltage", 9.1, Constants.TuningConstants.isTuningIntake)),
        SURFACE_SPEED(() -> 2.0),
        VELOCITY(() -> 40),
        TORQUE(() -> 8),
        HOLD(() -> 2),
        CLEAR_JAM(() -> 6),
        EJECTING(new LoggableTunedNumber("Intake/EjectingVoltage", -12.0,Constants.TuningConstants.isTuningIntake));

        public Mode mode() {
            return switch (this) {
                case SURFACE_SPEED -> Mode.SURFACE_VELOCITY;
                case VELOCITY -> Mode.ANGULAR_VELOCITY;
                case TORQUE -> Mode.TORQUE_CURRENT;
                case IDLING -> Mode.STOPPED;
                default -> Mode.VOLTAGE;
            };
        }

        public double reversalSeconds() { return this == CLEAR_JAM ? .15 : 0; }

        private final DoubleSupplier voltageSupplier;

        Goal(LoggableTunedNumber voltageSupplier) {
            this.voltageSupplier = voltageSupplier::get;
        }

        Goal(DoubleSupplier voltageSupplier) {
            this.voltageSupplier = voltageSupplier;
        }

        @Override
        public DoubleSupplier getVoltageSupplier() {
            return voltageSupplier;
        }
    }

    private Goal goal = Goal.IDLING;

    public Intake(IntakeIO io) {
        super("Intake", io, Ownership.SCHEDULER,
                new RollerProtection(new RollerProtection.Settings(40, 90, 0, .5, .06, .08, 3, false)),
                .0508, frc.robot.utils.simpleMechanisms.SimpleMechanismConstants.Roller.motorModel.freeSpeed
                        / frc.robot.utils.simpleMechanisms.SimpleMechanismConstants.Roller.reduction);
    }

    public Command runGoal(Goal requested) {
        return Commands.startEnd(() -> goal = requested, () -> goal = Goal.IDLING, this);
    }

    public Goal getGoal() {
        return goal;
    }

    @Override
    /**
     * A command which sets to idle, ejects, and then sets to idle again.
     */
    protected Command systemCheckCommand() {
        return Commands.sequence(
                Commands.runOnce(() -> goal = Goal.IDLING),
                Commands.run(() -> goal = Goal.EJECTING).withTimeout(1),
                Commands.runOnce(() -> {
                    if (Math.abs(getAppliedVolts() - Goal.EJECTING.value()) > .5) {
                        addFault(
                                "[System Check] Ejecting voltage not reached for subsystem:"
                                        + getName(),
                                false, true);
                    }
                }),
                Commands.runOnce(() -> goal = Goal.IDLING)).finallyDo(interrupted -> goal = Goal.IDLING);
    }
}
