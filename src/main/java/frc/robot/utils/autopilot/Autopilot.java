package frc.robot.utils.autopilot;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Radians;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.measure.LinearVelocity;

public class Autopilot {
  private APProfile profile;

  private final double dt = 0.020;

  public Autopilot(APProfile profile) {
    this.profile = profile;
  }

  public APResult calculate(Pose2d current, ChassisVelocities robotRelativeSpeeds, APTarget target) {
    Translation2d offset = toTargetCoordinateFrame(
        target.m_reference.getTranslation().minus(current.getTranslation()), target);

    if (offset.equals(Translation2d.ZERO)) {
      return new APResult(
          MetersPerSecond.zero(),
          MetersPerSecond.zero(),
          target.m_reference.getRotation());
    }

    Translation2d fieldRelativeSpeeds = new Translation2d(
        robotRelativeSpeeds.vx,
        robotRelativeSpeeds.vy).rotateBy(current.getRotation());

    Translation2d initial = toTargetCoordinateFrame(fieldRelativeSpeeds, target);
    double disp = offset.getNorm();
    if (target.m_entryAngle.isEmpty() || disp < profile.beelineRadius.in(Meters)) {
      Translation2d towardsTarget = offset.div(disp);
      Translation2d goal =
          towardsTarget.times(profile.constraints.calculateMaxVelocity(disp) + target.m_velocity);
      Translation2d out = correct(initial, goal);
      Translation2d velo = toGlobalCoordinateFrame(out, target);
      Rotation2d rot = getRotationTarget(current.getRotation(), target, disp);
      return new APResult(MetersPerSecond.of(velo.getX()), MetersPerSecond.of(velo.getY()), rot);
    }
    Translation2d goal = calculateSwirlyVelocity(offset, target);
    Translation2d out = correct(initial, goal);
    Translation2d velo = toGlobalCoordinateFrame(out, target);
    Rotation2d rot = getRotationTarget(current.getRotation(), target, disp);
    return new APResult(MetersPerSecond.of(velo.getX()), MetersPerSecond.of(velo.getY()), rot);
  }

  private Translation2d toTargetCoordinateFrame(Translation2d coords, APTarget target) {
    Rotation2d entryAngle = target.m_entryAngle.orElse(Rotation2d.ZERO);
    return coords.rotateBy(entryAngle.unaryMinus());
  }

  private Translation2d toGlobalCoordinateFrame(Translation2d coords, APTarget target) {
    Rotation2d entryAngle = target.m_entryAngle.orElse(Rotation2d.ZERO);
    return coords.rotateBy(entryAngle);
  }

  private Translation2d correct(Translation2d initial, Translation2d goal) {
    Rotation2d angleOffset = Rotation2d.ZERO;
    if (!goal.equals(Translation2d.ZERO)) {
      angleOffset = new Rotation2d(goal.getX(), goal.getY());
    }
    Translation2d adjustedGoal = goal.rotateBy(angleOffset.unaryMinus());
    Translation2d adjustedInitial = initial.rotateBy(angleOffset.unaryMinus());
    double initialI = adjustedInitial.getX();
    double goalI = adjustedGoal.getX();

    if (goalI > profile.constraints.velocity) {
      goalI = profile.constraints.velocity;
    }
    double adjustedI = Math.min(goalI,
        push(initialI, goalI, profile.constraints.acceleration));
    return new Translation2d(adjustedI, 0).rotateBy(angleOffset);
  }

  private double push(double start, double end, double accel) {
    double maxChange = accel * dt;
    if (Math.abs(start - end) < maxChange) {
      return end;
    }
    if (start > end) {
      return start - maxChange;
    }
    return start + maxChange;
  }

  private Translation2d calculateSwirlyVelocity(Translation2d offset, APTarget target) {
    double disp = offset.getNorm();
    Rotation2d theta = new Rotation2d(offset.getX(), offset.getY());
    double rads = theta.getRadians();
    double dist = calculateSwirlyLength(rads, disp);
    double vx = theta.getCos() - rads * theta.getSin();
    double vy = rads * theta.getCos() + theta.getSin();
    return new Translation2d(vx, vy)
        .div(Math.hypot(vx, vy)) 
        .times(profile.constraints.calculateMaxVelocity(dist) + target.m_velocity); 

  }

  private double calculateSwirlyLength(double theta, double radius) {
    if (theta == 0) {
      return radius;
    }
    theta = Math.abs(theta);
    double hypot = Math.hypot(theta, 1);
    double u1 = radius * hypot;
    double u2 = radius * Math.log(theta + hypot) / theta;
    return 0.5 * (u1 + u2);
  }

  private Rotation2d getRotationTarget(Rotation2d current, APTarget target, double dist) {
    if (target.m_rotationRadius.isEmpty()) {
      return target.m_reference.getRotation();
    }
    double radius = target.m_rotationRadius.get().in(Meters);
    if (radius > dist) {
      return target.m_reference.getRotation();
    } else {
      return current;
    }
  }

  public boolean atTarget(Pose2d current, APTarget target) {
    Pose2d goal = target.m_reference;
    boolean okXY = Math.hypot(current.getX() - goal.getX(),
        current.getY() - goal.getY()) <= profile.errorXY.in(Meters);
    boolean okTheta = Math.abs(current.getRotation().minus(goal.getRotation())
        .getRadians()) <= profile.errorTheta.in(Radians);
    return okXY && okTheta;
  }

  public record APResult(LinearVelocity vx, LinearVelocity vy, Rotation2d targetAngle) {
  }
}
