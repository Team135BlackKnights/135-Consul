package frc.robot.subsystems.advancedMechs.axis;

import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.RobotState;
import frc.robot.utils.maths.TimeUtil;

public final class Axis {
    public record Gains(double p, double d, double s, double v, double gravity) {
        public Gains {
            if (!Double.isFinite(p + d + s + v + gravity)) throw new IllegalArgumentException("Invalid axis gains");
        }
        public static final Gains ARM = new Gains(160, 20, 5.2, 0, 0);
        public static final Gains AZIMUTH = new Gains(6, .5, 0, 0, 0);
        public static final Gains AZIMUTH_RIGHT = new Gains(6, .2, 0, 0, 0);
        public static final Gains HOOD = new Gains(50, .35, 0, 0, 0);
        public static final Gains FLYWHEEL = new Gains(.098, 0, 0, .115, 0);
    }
    public record Config(double min, double max, double homeVolts, double stallAmps,
            boolean useSwitch, double dwell, double timeout, double tolerance, Gains gains) {
        public Config {
            if (!(min < max && homeVolts != 0 && Math.abs(homeVolts) <= 12 && stallAmps > 0
                    && dwell > 0 && timeout > dwell && tolerance > 0
                    && Double.isFinite(min + max + stallAmps + timeout + tolerance)))
                throw new IllegalArgumentException("Invalid axis configuration");
        }
    }

    public enum State { UNCALIBRATED, HOMING, READY, FAULT }
    public final AxisIO io;
    public final AxisInputsAutoLogged inputs = new AxisInputsAutoLogged();
    public final Config config;
    private final String name;
    private State state = State.UNCALIBRATED;
    private double started, contact, target;

    public Axis(String name, Config config, AxisIO io) {
        this.name = name;
        this.config = config;
        this.io = io;
    }

    public State state() { return state; }
    public boolean homed() { return state == State.READY; }
    public boolean atGoal() {
        return homed() && inputs.connected && Math.abs(inputs.position - target) <= config.tolerance;
    }

    public void home() {
        if (!RobotState.isEnabled() || state == State.HOMING) return;
        state = State.HOMING;
        started = TimeUtil.getLogTimeSeconds();
        contact = Double.NaN;
    }

    public void stop() {
        if (state == State.HOMING) state = State.UNCALIBRATED;
        io.stop();
    }

    public void update(double requested, boolean active) {
        io.read(inputs);
        Logger.processInputs(name, inputs);
        double now = TimeUtil.getLogTimeSeconds();
        if (!inputs.connected || (config.useSwitch && !inputs.referenceConnected)
                || !Double.isFinite(requested + inputs.velocity + inputs.position + inputs.torqueAmps)) state = State.FAULT;
        if (!RobotState.isEnabled() || state == State.FAULT) stop();
        else if (state == State.HOMING) {
            boolean hit = config.useSwitch ? inputs.reference : Math.abs(inputs.torqueAmps) >= config.stallAmps;
            if (!hit) contact = Double.NaN;
            else if (Double.isNaN(contact)) contact = now;
            if (now - started >= config.timeout || now < started) {
                state = State.FAULT;
                io.stop();
            } else if (hit && now - contact >= config.dwell) {
                io.stop();
                target = config.homeVolts < 0 ? config.min : config.max;
                state = io.seed(target) ? State.READY : State.FAULT;
            } else if (hit && config.useSwitch) io.stop();
            else io.voltage(config.homeVolts);
        } else if (active && homed()) {
            target = Math.clamp(requested, config.min, config.max);
            double error = target - inputs.position;
            var g = config.gains;
            double volts = (g.p * error - g.d * inputs.velocity) / (2 * Math.PI)
                    + g.gravity * Math.cos(inputs.position)
                    + (Math.abs(error) > config.tolerance ? Math.copySign(g.s, error) : 0);
            if ((volts < 0 && inputs.position <= config.min) || (volts > 0 && inputs.position >= config.max)
                    || !Double.isFinite(volts)) io.stop();
            else io.voltage(Math.clamp(volts, -12, 12));
        } else io.stop();
        Logger.recordOutput(name + "/Calibration", state.name());
        Logger.recordOutput(name + "/TargetRadians", target);
        Logger.recordOutput(name + "/AtGoal", atGoal());
    }
}
