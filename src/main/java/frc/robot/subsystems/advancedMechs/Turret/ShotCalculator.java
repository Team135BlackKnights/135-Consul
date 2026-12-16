package frc.robot.subsystems.advancedMechs.Turret;

import frc.robot.utils.maths.BoundedMedian;
import frc.robot.utils.maths.MonotoneCubicInterp;
import java.util.Optional;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.littletonrobotics.junction.Logger;

public final class ShotCalculator {
    public record Solution(double azimuth, double hood, double speed, double flightTime, double distance) {}

    public static final class Profile {
        private final MonotoneCubicInterp hood = new MonotoneCubicInterp();
        private final MonotoneCubicInterp speed = new MonotoneCubicInterp();
        private final MonotoneCubicInterp time = new MonotoneCubicInterp();
        private double min = Double.POSITIVE_INFINITY, max = 0;

        public Profile point(double meters, double rpm, double radians, double seconds) {
            if (!(meters > 0 && rpm > 0 && seconds > 0 && Double.isFinite(meters + rpm + radians + seconds)))
                throw new IllegalArgumentException("Invalid calibration sample");
            hood.put(meters, radians);
            speed.put(meters, rpm * Math.PI / 30);
            time.put(meters, seconds);
            min = Math.min(min, meters);
            max = Math.max(max, meters);
            return this;
        }

        public static Profile competitionDefaults() {
            return new Profile()
                    .point(1.215, 3100.0, Math.toRadians(16.50), 1.040)
                    .point(1.536, 3100.0, Math.toRadians(18.00), 0.930)
                    .point(1.791, 3150.0, Math.toRadians(19.00), 1.040)
                    .point(1.964, 3200.0, Math.toRadians(20.00), 1.100)
                    .point(2.235, 3300.0, Math.toRadians(24.00), 1.000)
                    .point(2.515, 3550.0, Math.toRadians(26.00), 1.000)
                    .point(2.800, 3700.0, 0.48, 1.160)
                    .point(3.007, 3800.0, 0.51, 1.180)
                    .point(3.294, 3900.0, 0.54, 1.200)
                    .point(3.490, 4025.0, 0.57, 1.210)
                    .point(3.747, 4250.0, 0.59, 1.220);
        }
    }

    private final Profile profile;
    private final BoundedMedian filter = new BoundedMedian(2, .30);
    private final String path;

    public ShotCalculator(String name, Profile profile) {
        this.profile = profile;
        path = name + "/Shot/";
    }

    public void reset() { filter.reset(); }

    public Optional<Solution> solve(Pose2d robot, ChassisVelocities velocity, Transform2d mount, Translation2d target) {
        var origin = robot.transformBy(mount);
        var offset = mount.getTranslation();
        var fieldVelocity = new Translation2d(velocity.vx - velocity.omega * offset.getY(),
                velocity.vy + velocity.omega * offset.getX()).rotateBy(robot.getRotation());
        var delta = target.minus(origin.getTranslation());
        double range = delta.getNorm();
        if (!Double.isFinite(range + fieldVelocity.getNorm()) || range < 1e-6 || profile.min > profile.max)
            return invalid();
        double flight = 0;
        for (int i = 0; i < 3; i++) {
            flight = profile.time.get(Math.clamp(range, profile.min, profile.max));
            range = delta.minus(fieldVelocity.times(flight)).getNorm();
            if (!Double.isFinite(range)) return invalid();
        }
        if (range < profile.min || range > profile.max) return invalid();
        double filtered = filter.update(flight);
        var lead = delta.minus(fieldVelocity.times(filtered));
        range = lead.getNorm();
        if (!(range >= profile.min && range <= profile.max)) return invalid();
        double yaw = Math.atan2(lead.getY(), lead.getX()) - origin.getRotation().getRadians();
        var solution = new Solution(Math.atan2(Math.sin(yaw), Math.cos(yaw)), profile.hood.get(range),
                profile.speed.get(range), filtered, range);
        Logger.recordOutput(path + "Valid", true);
        Logger.recordOutput(path + "Distance", range);
        Logger.recordOutput(path + "RawFlightSec", flight);
        Logger.recordOutput(path + "FilteredFlightSec", filtered);
        Logger.recordOutput(path + "PredictedTarget", origin.getTranslation().plus(lead));
        return Optional.of(solution);
    }

    private Optional<Solution> invalid() {
        reset();
        Logger.recordOutput(path + "Valid", false);
        return Optional.empty();
    }
}
