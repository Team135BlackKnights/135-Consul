package frc.robot.utils.autopilot;

public class APConstraints {
  protected double velocity;
  protected double acceleration;
  protected double jerk;

  protected final double x0;

  protected final double v0;

  public APConstraints() {
    this(Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY);
  }

  public APConstraints(double velocity, double acceleration, double jerk) {
    this.velocity = velocity;
    this.acceleration = acceleration;
    this.jerk = jerk;

    x0 = Math.pow(acceleration, 3.0) / (18.0 * jerk * jerk);
    v0 = jerkConstrainedVelocity(x0);
  }

  public APConstraints(double acceleration, double jerk) {
    this(Double.POSITIVE_INFINITY, acceleration, jerk);
  }

  public APConstraints withVelocity(double newVelocity) {
    return new APConstraints(newVelocity, this.acceleration, this.jerk);
  }

  public APConstraints withAcceleration(double newAcceleration) {
    return new APConstraints(this.velocity, newAcceleration, this.jerk);
  }

  public APConstraints withJerk(double newJerk) {
    return new APConstraints(this.velocity, this.acceleration, newJerk);
  }

  protected double calculateMaxVelocity(double dist) {
    if (dist > x0) {
      return accelerationConstrainedVelocity(dist);
    }
    return jerkConstrainedVelocity(dist);
  }

  private double accelerationConstrainedVelocity(double dist) {
    return Math.sqrt(v0 * v0 + 2.0 * acceleration * (dist - x0));
  }

  private double jerkConstrainedVelocity(double dist) {
    return Math.pow((4.5 * Math.pow(dist, 2.0)) * jerk, 1.0 / 3.0);
  }
}
