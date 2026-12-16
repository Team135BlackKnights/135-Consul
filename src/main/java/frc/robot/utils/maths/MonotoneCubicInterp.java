package frc.robot.utils.maths;

import java.util.ArrayList;
import java.util.List;

public final class MonotoneCubicInterp {
    private double[] tangents;
    private final List<Double> xValues = new ArrayList<>();
    private final List<Double> yValues = new ArrayList<>();
    public void put(double x, double y) {
      if (!Double.isFinite(x) || !Double.isFinite(y)) throw new IllegalArgumentException("Nonfinite calibration point");
      tangents = null;
      int insertIndex = 0;
      while (insertIndex < xValues.size() && xValues.get(insertIndex) < x - 1e-9) {
        insertIndex++;
      }
      if (insertIndex < xValues.size() && Math.abs(xValues.get(insertIndex) - x) < 1e-9) {
        yValues.set(insertIndex, y);
        return;
      }
      xValues.add(insertIndex, x);
      yValues.add(insertIndex, y);
    }
    public double get(double x) {
      if (!Double.isFinite(x)) throw new IllegalArgumentException("Nonfinite input");
      int size = xValues.size();
      if (size == 0) {
        throw new IllegalStateException("Empty calibration curve");
      }
      if (size == 1) {
        return yValues.get(0);
      }
      if (tangents == null) tangents = computeTangents();
      if (x <= xValues.get(0)) {
        return yValues.get(0) + tangents[0] * (x - xValues.get(0));
      }
      if (x >= xValues.get(size - 1)) {
        return yValues.get(size - 1) + tangents[size - 1] * (x - xValues.get(size - 1));
      }
      int interval = 0;
      while (interval < size - 2 && x > xValues.get(interval + 1)) {
        interval++;
      }
      double x0 = xValues.get(interval);
      double x1 = xValues.get(interval + 1);
      double y0 = yValues.get(interval);
      double y1 = yValues.get(interval + 1);
      double h = x1 - x0;
      double t = (x - x0) / h;
      double t2 = t * t;
      double t3 = t2 * t;
      double h00 = (2.0 * t3) - (3.0 * t2) + 1.0;
      double h10 = t3 - (2.0 * t2) + t;
      double h01 = (-2.0 * t3) + (3.0 * t2);
      double h11 = t3 - t2;
      return h00 * y0
          + h10 * h * tangents[interval]
          + h01 * y1
          + h11 * h * tangents[interval + 1];
    }
    private double[] computeTangents() {
      int size = xValues.size();
      double[] tangents = new double[size];
      if (size == 2) {
        double slope = slope(0);
        tangents[0] = slope;
        tangents[1] = slope;
        return tangents;
      }
      tangents[0] = endpointTangent(0);
      tangents[size - 1] = endpointTangent(size - 1);
      for (int i = 1; i < size - 1; i++) {
        double previousSlope = slope(i - 1);
        double nextSlope = slope(i);
        if (previousSlope == 0.0
            || nextSlope == 0.0
            || Math.signum(previousSlope) != Math.signum(nextSlope)) {
          tangents[i] = 0.0;
          continue;
        }
        double previousStep = xValues.get(i) - xValues.get(i - 1);
        double nextStep = xValues.get(i + 1) - xValues.get(i);
        double weightA = (2.0 * nextStep) + previousStep;
        double weightB = nextStep + (2.0 * previousStep);
        tangents[i] =
            (weightA + weightB) / ((weightA / previousSlope) + (weightB / nextSlope));
      }
      return tangents;
    }
    private double endpointTangent(int endpointIndex) {
      if (endpointIndex == 0) {
        double h0 = xValues.get(1) - xValues.get(0);
        double h1 = xValues.get(2) - xValues.get(1);
        double delta0 = slope(0);
        double delta1 = slope(1);
        double tangent = (((2.0 * h0) + h1) * delta0 - (h0 * delta1)) / (h0 + h1);
        return clampEndpointTangent(tangent, delta0, delta1);
      }
      int last = xValues.size() - 1;
      double h0 = xValues.get(last - 1) - xValues.get(last - 2);
      double h1 = xValues.get(last) - xValues.get(last - 1);
      double delta0 = slope(last - 2);
      double delta1 = slope(last - 1);
      double tangent = (((2.0 * h1) + h0) * delta1 - (h1 * delta0)) / (h0 + h1);
      return clampEndpointTangent(tangent, delta1, delta0);
    }
    private double clampEndpointTangent(double tangent, double edgeSlope, double adjacentSlope) {
      if (Math.signum(tangent) != Math.signum(edgeSlope)) {
        return 0.0;
      }
      if (Math.signum(edgeSlope) != Math.signum(adjacentSlope)
          && Math.abs(tangent) > Math.abs(3.0 * edgeSlope)) {
        return 3.0 * edgeSlope;
      }
      return tangent;
    }
    private double slope(int intervalIndex) {
      double dx = xValues.get(intervalIndex + 1) - xValues.get(intervalIndex);
      if (Math.abs(dx) < 1e-9) {
        return 0.0;
      }
      return (yValues.get(intervalIndex + 1) - yValues.get(intervalIndex)) / dx;
    }
  }
