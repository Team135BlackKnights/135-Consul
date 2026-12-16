package frc.robot.subsystems.advancedMechs.Turret;

import org.wpilib.math.geometry.Rotation2d;

import frc.robot.subsystems.advancedMechs.axis.*;
import frc.robot.utils.drive.DriveConstraintManager;
import frc.robot.utils.maths.TimeUtil;
import java.util.Optional;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.system.DCMotor;

public final class Turret extends Mechanism {
    public record Config(Axis.Config azimuth, Axis.Config hood, Axis.Gains flywheel, double rpmOffset,
            double rpmTolerance, double maxRpm, double hoodOffset, double feederVolts, double stableSeconds) {
        public Config {
            if (!(rpmTolerance > 0 && maxRpm > rpmTolerance && Math.abs(feederVolts) <= 12 && stableSeconds >= 0
                    && Double.isFinite(rpmOffset + maxRpm + hoodOffset + stableSeconds)))
                throw new IllegalArgumentException("Invalid turret configuration");
        }

        public static Config defaults() {
            return new Config(new Axis.Config(-.2, 5.7, -1, 10, true, .2, 5, Math.toRadians(3), Axis.Gains.AZIMUTH),
                    new Axis.Config(Math.toRadians(12), Math.toRadians(43), -4, 2.5, true, .06, 3,
                            Math.toRadians(.5), Axis.Gains.HOOD), Axis.Gains.FLYWHEEL, 100, 800, 6000, 0, 6, .1);
        }
    }

    public enum Goal { IDLE, HOME, TRACK, FEED }
    private final Axis azimuth, hood;
    private final AxisIO flywheel, feeder;
    private final AxisInputsAutoLogged wheel = new AxisInputsAutoLogged(), feed = new AxisInputsAutoLogged();
    private final Config config;
    private final ShotCalculator calculator;
    private Goal goal = Goal.IDLE;
    private Supplier<Optional<ShotCalculator.Solution>> solution = Optional::empty;
    private boolean ready;
    private ShotSimulation simulation;
    private Supplier<Pose2d> simPose;
    private Supplier<ChassisVelocities> simSpeeds;
    private Transform2d simMount;

    public void configureShotSimulation(double releaseHeight, double targetHeight) {
        simulation = new ShotSimulation(getName(), releaseHeight, targetHeight);
    }
    private double steadySince = Double.NaN;

    public Turret(String name, Config config, ShotCalculator.Profile profile, AxisIO azimuthIO,
            AxisIO hoodIO, AxisIO flywheel, AxisIO feeder) {
        super(name);
        this.config = config;
        this.flywheel = flywheel;
        this.feeder = feeder;
        calculator = new ShotCalculator(name, profile);
        azimuth = new Axis(name + "/Azimuth", config.azimuth, azimuthIO);
        hood = new Axis(name + "/Hood", config.hood, hoodIO);
        track("Azimuth", azimuthIO, azimuth.inputs);
        track("Hood", hoodIO, hood.inputs);
        track("Flywheel", flywheel, wheel);
        track("Feeder", feeder, feed);
    }

    public void registerDriveLimits(double speed, double acceleration, double yawTrust) {
        DriveConstraintManager.register(getName(), () -> goal == Goal.FEED || goal == Goal.TRACK,
                speed, acceleration, yawTrust, false);
    }

    public static Turret simulated(String name) {
        Config c = Config.defaults();
        var motor = DCMotor.getKrakenX44Foc(1);
        return new Turret(name, c, ShotCalculator.Profile.competitionDefaults(),
                new SimAxisIO(motor, 7.7, .0424, c.azimuth.min(), c.azimuth.max()),
                new SimAxisIO(motor, 50.0 / 12 * 19 / 15, .0101, c.hood.min(), c.hood.max()),
                new SimAxisIO(DCMotor.getKrakenX60Foc(1), 1, .0048, -Double.MAX_VALUE, Double.MAX_VALUE),
                new SimAxisIO(motor, 2, .0005, -Double.MAX_VALUE, Double.MAX_VALUE));
    }

    public boolean ready() { return ready; }
    public Goal goal() { return goal; }

    public Command home() {
        return run(c -> {
            stop();
            goal = Goal.HOME;
            azimuth.home();
            hood.home();
            c.waitUntil(() -> azimuth.state() == Axis.State.FAULT || hood.state() == Axis.State.FAULT
                || (azimuth.homed() && hood.homed()));
        }).whenExited(this::stop).named("Home " + getName());
    }

    public Command trackTarget(Supplier<Pose2d> robot, Supplier<ChassisVelocities> speeds,
            Transform2d mount, Supplier<Translation2d> target, boolean feedWhenReady) {
        return trackSolution(() -> {
            simPose = robot;
            simSpeeds = speeds;
            simMount = mount;
            return calculator.solve(robot.get(), speeds.get(), mount, target.get());
        }, feedWhenReady);
    }

    public Command trackSolution(Supplier<Optional<ShotCalculator.Solution>> supplier, boolean feedWhenReady) {
        return run(c -> {
            stop();
            simPose = null;
            solution = supplier;
            goal = feedWhenReady ? Goal.FEED : Goal.TRACK;
            c.park();
        }).whenExited(this::stop).named("Track target");
    }

    public void stop() {
        goal = Goal.IDLE;
        solution = Optional::empty;
        ready = false;
        steadySince = Double.NaN;
        calculator.reset();
        azimuth.stop();
        hood.stop();
        feeder.stop();
        flywheel.stop();
    }

    protected void subsystemPeriodic() {
        if (!RobotState.isEnabled() && goal != Goal.IDLE) stop();
        flywheel.read(wheel);
        feeder.read(feed);
        Logger.processInputs(getName() + "/Flywheel", wheel);
        Logger.processInputs(getName() + "/Feeder", feed);
        var result = solution.get();
        double yaw = 0, angle = 0, speed = 0;
        boolean valid = result.isPresent();
        if (valid) {
            var shot = result.get();
            yaw = shot.azimuth();
            double turn = Math.PI * 2;
            double first = Math.ceil((config.azimuth.min() - yaw) / turn);
            double last = Math.floor((config.azimuth.max() - yaw) / turn);
            if (first <= last) yaw += turn * Math.clamp(Math.rint((azimuth.inputs.position - yaw) / turn), first, last);
            else yaw = Double.NaN;
            angle = shot.hood() + config.hoodOffset;
            speed = shot.speed() + config.rpmOffset * Math.PI / 30;
            valid = yaw >= config.azimuth.min() && yaw <= config.azimuth.max()
                    && angle >= config.hood.min() && angle <= config.hood.max()
                    && speed > 0 && speed <= config.maxRpm * Math.PI / 30;
        }
        boolean enabled = valid && wheel.connected && feed.connected && azimuth.homed() && hood.homed()
                && Double.isFinite(wheel.velocity);
        azimuth.update(valid ? yaw : 0, enabled);
        hood.update(valid ? angle : 0, enabled);
        enabled &= azimuth.homed() && hood.homed();
        if (enabled) {
            var gains = config.flywheel;
            double volts = gains.s() + (gains.v() * speed + gains.p() * (speed - wheel.velocity)) / (2 * Math.PI);
            flywheel.voltage(Math.clamp(volts, -12, 12));
        } else flywheel.stop();
        boolean atSpeed = enabled && Math.abs(wheel.velocity - speed) < config.rpmTolerance * Math.PI / 30;
        double now = TimeUtil.getLogTimeSeconds();
        if (!atSpeed || !hood.atGoal() || !azimuth.atGoal()) steadySince = Double.NaN;
        else if (Double.isNaN(steadySince)) steadySince = now;
        ready = now - steadySince >= config.stableSeconds;
        if (goal == Goal.FEED && ready) feeder.voltage(config.feederVolts);
        else feeder.stop();
        if (simulation != null && simPose != null && frc.robot.Constants.currentMode == frc.robot.Constants.Mode.SIM)
            simulation.update(goal == Goal.FEED && ready, simPose.get(), simMount, simSpeeds.get(),
                    azimuth.inputs.position, result.orElse(null));
        String key = getName() + "/Readiness/";
        Logger.recordOutput(key + "Connected", wheel.connected && feed.connected && hood.inputs.connected && azimuth.inputs.connected);
        Logger.recordOutput(key + "Homed", hood.homed() && azimuth.homed());
        Logger.recordOutput(key + "Solution", valid);
        Logger.recordOutput(key + "AtSpeed", atSpeed);
        Logger.recordOutput(key + "Ready", ready);
        Logger.recordOutput(getName() + "/Goal", goal.name());
        Logger.recordOutput(getName() + "/RequestedRadPerSec", speed);
    }

    public final class TurretMath {
        private static final int turretTeeth = 77;
        private static final int idlerTeeth = 10;
        private static final double enc1GearTeeth = 36;
        private static final double enc2GearTeeth = 34;
        private static final double enc1ToEnc2Ratio = enc1GearTeeth / enc2GearTeeth;
        private static final double gearGreatestCommonDivisor = greatestCommonDivisor(enc1GearTeeth, enc2GearTeeth);
        private static final int enc1CyclesForPeriod = (int) (enc2GearTeeth / gearGreatestCommonDivisor);

        private static final double twoPi = 2.0 * Math.PI;
        private static final double turretRatio = (double) turretTeeth / idlerTeeth;
        private static final double combinedRatio = turretRatio * enc1ToEnc2Ratio;
        private static final double turretPeriod = twoPi * (idlerTeeth / (double) turretTeeth) * enc1CyclesForPeriod;
        private static final double enc1ModSpan = twoPi / turretRatio;
        private static final int maxIterations = (int) Math.ceil(turretPeriod / enc1ModSpan) + 2;

        private TurretMath() {

        }

        public static double turretAngleFromEncoders(Rotation2d enc1Angle, Rotation2d enc2Angle) {
            return turretAngleFromEncoders(enc1Angle, enc2Angle, 1e-4);
        }

        public static double turretAngleFromEncoders(Rotation2d enc1Angle,
                Rotation2d enc2Angle,
                double tolerance) {
            double baseSolution = mod(-enc1Angle.getRadians() / turretRatio, enc1ModSpan);
            for (int k = 0; k < maxIterations; k++) {
                double candidate = baseSolution + k * enc1ModSpan;
                if (candidate > turretPeriod + tolerance) {
                    break;
                }

                double predictedEnc2 = wrapToTwoPi(combinedRatio * candidate);
                double error = Math.abs(wrapToPi(predictedEnc2 - enc2Angle.getRadians()));
                if (error <= tolerance) {
                    return candidate;
                }
            }

            throw new IllegalArgumentException(
                    "No valid encoder solution");
        }

        private static double wrapToTwoPi(double angleRad) {
            double wrapped = angleRad % twoPi;
            return wrapped < 0 ? wrapped + twoPi : wrapped;
        }

        private static double wrapToPi(double angleRad) {
            double wrapped = (angleRad + Math.PI) % twoPi;
            if (wrapped < 0) {
                wrapped += twoPi;
            }
            return wrapped - Math.PI;
        }

        private static double mod(double value, double modulus) {
            double result = value % modulus;
            return result < 0 ? result + modulus : result;
        }

        private static double greatestCommonDivisor(double a, double b) {
            final double EPS = 1e-10;
            a = Math.abs(a);
            b = Math.abs(b);
            if (a < EPS)
                return b;
            if (b < EPS)
                return a;
            while (b > EPS) {
                double temp = b;
                b = a % b;
                a = temp;
            }
            return a;
        }
    }
}
