package frc.robot.commands.auto;

import frc.robot.commands.drive.vision.ObjectIntakeAssist;
import java.util.function.BooleanSupplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;

public final class AutoIntake {
    public static Command create(ObjectIntakeAssist assist, Command intake, BooleanSupplier captured, double timeout) {
        if (!Double.isFinite(timeout) || timeout <= 0) throw new IllegalArgumentException("Invalid intake timeout");
        var drive = assist.drive();
        return Commands.run(assist::approach, drive).raceWith(intake)
                .until(captured).withTimeout(timeout).finallyDo(interrupted -> drive.stopModules())
                .withName("AutoIntake");
    }
}
