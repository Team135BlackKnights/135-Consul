package frc.robot.commands.auto;

import frc.robot.commands.drive.vision.ObjectIntakeAssist;
import java.util.function.BooleanSupplier;
import org.wpilib.command3.Command;

public final class AutoIntake {
    public static Command create(ObjectIntakeAssist assist, Command intake, BooleanSupplier captured, double timeout) {
        if (!Double.isFinite(timeout) || timeout <= 0) throw new IllegalArgumentException("Invalid intake timeout");
        var drive = assist.drive();
        var approach = drive.runRepeatedly(assist::approach).named("Approach object");
        var race = Command.race(approach, intake).until(captured).named("Acquire");
        return Command.requiring(race.requirements()).executing(c -> {
            assist.reset();
            c.await(race.withTimeout(org.wpilib.units.Units.Seconds.of(timeout)));
        }).whenExited(() -> {
            assist.reset();
            drive.stopModules();
        }).named("AutoIntake");
    }
}
