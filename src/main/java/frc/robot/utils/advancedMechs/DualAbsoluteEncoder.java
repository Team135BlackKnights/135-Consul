package frc.robot.utils.advancedMechs;

import java.util.OptionalDouble;

public final class DualAbsoluteEncoder {
    public enum Status { VALID, INVALID_READING, NO_MATCH, AMBIGUOUS }
    public record Result(Status status, OptionalDouble rotations, double residual, int candidates) {}
    private final double firstRatio, secondRatio, firstOffset, secondOffset, min, max, tolerance;

    public DualAbsoluteEncoder(double firstRatio, double secondRatio, double firstOffset, double secondOffset,
            double minRotations, double maxRotations, double toleranceRotations) {
        if (!(firstRatio != 0 && secondRatio != 0 && minRotations < maxRotations
                && toleranceRotations > 0 && toleranceRotations < .5
                && Double.isFinite(firstRatio + secondRatio + firstOffset + secondOffset + minRotations + maxRotations)
                && Math.abs(firstRatio) * (maxRotations - minRotations) < 10000))
            throw new IllegalArgumentException("Invalid signed encoder ratios or range");
        this.firstRatio = firstRatio;
        this.secondRatio = secondRatio;
        this.firstOffset = firstOffset;
        this.secondOffset = secondOffset;
        min = minRotations;
        max = maxRotations;
        tolerance = toleranceRotations;
    }

    public Result solve(double first, double second) {
        if (!Double.isFinite(first + second)) return new Result(Status.INVALID_READING, OptionalDouble.empty(), Double.NaN, 0);
        double phase = Math.IEEEremainder(first - firstOffset, 1);
        double start = Math.ceil(Math.min(min * firstRatio, max * firstRatio) - phase);
        double end = Math.floor(Math.max(min * firstRatio, max * firstRatio) - phase);
        int matches = 0;
        double solution = 0, best = Double.POSITIVE_INFINITY;
        for (int i = 0; i <= end - start && i <= 10000; i++) {
            double candidate = (phase + start + i) / firstRatio;
            double error = Math.abs(Math.IEEEremainder(candidate * secondRatio + secondOffset - second, 1));
            best = Math.min(best, error);
            if (error <= tolerance) {
                matches++;
                solution = candidate;
            }
        }
        if (matches == 1) return new Result(Status.VALID, OptionalDouble.of(solution), best, matches);
        return new Result(matches == 0 ? Status.NO_MATCH : Status.AMBIGUOUS, OptionalDouble.empty(), best, matches);
    }
}
