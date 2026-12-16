package frc.robot.utils.drive;

import java.util.LinkedHashMap;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;
import frc.robot.subsystems.drive.FastSwerve.Swerve.ModuleLimits;

public final class DriveConstraintManager {
    private record Rule(BooleanSupplier active, double speed, double acceleration, double yawTrust, boolean auto) {}
    private static final LinkedHashMap<String, Rule> rules = new LinkedHashMap<>();

    public static void register(String name, BooleanSupplier active, double speed, double acceleration,
            double yawTrust, boolean auto) {
        if (!(speed > 0 && speed <= 1 && acceleration > 0 && acceleration <= 1 && yawTrust > 0 && yawTrust <= 1))
            throw new IllegalArgumentException("Constraint scales must be in (0, 1]");
        rules.put(name, new Rule(active, speed, acceleration, yawTrust, auto));
    }

    public static double yawTrust() {
        double scale = 1;
        for (Rule rule : rules.values()) if (rule.active.getAsBoolean()) scale = Math.min(scale, rule.yawTrust);
        return scale;
    }

    public static ModuleLimits resolve(ModuleLimits base, boolean auto) {
        double speed = 1, acceleration = 1;
        for (var entry : rules.entrySet()) {
            Rule rule = entry.getValue();
            boolean active = (!auto || rule.auto) && rule.active.getAsBoolean();
            Logger.recordOutput("Drive/Constraints/" + entry.getKey(), active);
            if (active) {
                speed = Math.min(speed, rule.speed);
                acceleration = Math.min(acceleration, rule.acceleration);
            }
        }
        Logger.recordOutput("Drive/Constraints/YawTrust", yawTrust());
        if (speed == 1 && acceleration == 1) return base;
        return new ModuleLimits(base.maxDriveVelocity() * speed, base.maxDriveAcceleration() * acceleration,
                base.maxSteeringVelocity());
    }
}
