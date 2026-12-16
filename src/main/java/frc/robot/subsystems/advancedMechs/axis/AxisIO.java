package frc.robot.subsystems.advancedMechs.axis;

import org.littletonrobotics.junction.AutoLog;
import com.ctre.phoenix6.hardware.TalonFX;

public interface AxisIO {
    @AutoLog
    class AxisInputs {
        public boolean connected, reference, referenceConnected;
        public double position, velocity, torqueAmps, supplyAmps, temperature, volts;
    }

    void read(AxisInputs inputs);
    void voltage(double volts);
    boolean seed(double radians);
    default void stop() { voltage(0); }
    default void currentLimit(int amps) {}
    default TalonFX motor() { return null; }
}
