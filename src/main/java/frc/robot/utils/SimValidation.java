package frc.robot.utils;

public final class SimValidation {
    public static double positive(String parameter, double value) {
        if (!Double.isFinite(value) || value <= 0)
            throw new IllegalArgumentException(parameter + " must be positive and finite, got " + value);
        return value;
    }
}
