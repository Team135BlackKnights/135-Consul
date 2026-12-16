package frc.robot.subsystems.simpleMechanisms.roller;

public final class RollerProtection {
    public enum Phase { NORMAL, PAUSE, RETRY, FAULT }
    public record Settings(double supplyLimit, double torqueLimit, double stallSpeed,
            double delay, double offTime, double onTime, int retries, boolean reverse) {
        public Settings {
            if (!(supplyLimit > 0 && torqueLimit > 0 && stallSpeed >= 0 && delay > 0 && offTime > 0
                    && onTime > 0 && retries >= 0 && Double.isFinite(delay + offTime + onTime + stallSpeed)))
                throw new IllegalArgumentException("Invalid roller protection settings");
        }
    }

    private final Settings settings;
    private Phase phase = Phase.NORMAL;
    private double since = Double.NaN;
    private int attempts;

    public RollerProtection(Settings settings) { this.settings = settings; }
    public Phase phase() { return phase; }
    public int attempts() { return attempts; }

    public void reset() {
        phase = Phase.NORMAL;
        attempts = 0;
        since = Double.NaN;
    }

    public double scale(double now, double supply, double torque, double speed) {
        boolean overload = Math.abs(supply) >= settings.supplyLimit || Math.abs(torque) >= settings.torqueLimit;
        boolean stalled = settings.stallSpeed > 0 && Math.abs(speed) < settings.stallSpeed;
        if (phase == Phase.NORMAL) {
            if (!overload && !stalled) since = Double.NaN;
            else if (Double.isNaN(since)) since = now;
            else if (now - since >= settings.delay) pause(now);
        } else if (phase == Phase.PAUSE && now - since >= settings.offTime) {
            phase = Phase.RETRY;
            since = now;
        } else if (phase == Phase.RETRY && now - since >= settings.onTime) {
            if (overload || stalled) pause(now);
            else {
                phase = Phase.NORMAL;
                since = Double.NaN;
            }
        }
        return switch (phase) {
            case PAUSE, FAULT -> 0;
            case RETRY -> settings.reverse ? -1 : 1;
            case NORMAL -> 1;
        };
    }

    private void pause(double now) {
        phase = attempts >= settings.retries ? Phase.FAULT : Phase.PAUSE;
        if (phase == Phase.PAUSE) attempts++;
        since = now;
    }
}
