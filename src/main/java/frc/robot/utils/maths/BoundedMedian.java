package frc.robot.utils.maths;

import java.util.Arrays;

public final class BoundedMedian {
    private final double[] samples, sorted;
    private final double maxStep;
    private int size, index;
    private double last = Double.NaN;

    public BoundedMedian(int window, double maxStep) {
        if (window < 1 || !(maxStep > 0)) throw new IllegalArgumentException("Invalid filter settings");
        samples = new double[window];
        sorted = new double[window];
        this.maxStep = maxStep;
    }

    public double update(double input) {
        if (!Double.isFinite(input)) return last;
        samples[index] = input;
        index = (index + 1) % samples.length;
        size = Math.min(size + 1, samples.length);
        System.arraycopy(samples, 0, sorted, 0, size);
        Arrays.sort(sorted, 0, size);
        double median = 0.5 * sorted[(size - 1) / 2] + 0.5 * sorted[size / 2];
        last = Double.isFinite(last) ? Math.clamp(median, last - maxStep, last + maxStep) : median;
        return last;
    }

    public void reset() {
        size = index = 0;
        last = Double.NaN;
    }
}
