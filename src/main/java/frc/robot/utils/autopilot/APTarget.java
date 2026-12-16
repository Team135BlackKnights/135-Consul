package frc.robot.utils.autopilot;

import java.util.Optional;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.measure.Distance;

public class APTarget {
  protected Pose2d m_reference;
  protected Optional<Rotation2d> m_entryAngle;
  protected double m_velocity;
  protected Optional<Distance> m_rotationRadius;

  public APTarget(Pose2d pose) {
    m_reference = pose;
    m_velocity = 0;
    m_entryAngle = Optional.empty();
    m_rotationRadius = Optional.empty();
  }

  public APTarget withReference(Pose2d reference) {
    APTarget target = this.clone();
    target.m_reference = reference;
    return target;
  }

  public APTarget withEntryAngle(Rotation2d entryAngle) {
    APTarget target = this.clone();
    target.m_entryAngle = Optional.of(entryAngle);
    return target;
  }

  public APTarget withVelocity(double velocity) {
    APTarget target = this.clone();
    target.m_velocity = velocity;
    return target;
  }

  public APTarget withRotationRadius(Distance radius) {
    APTarget copy = this.clone();
    copy.m_rotationRadius = Optional.of(radius);
    return copy;
  }

  public Pose2d getReference() {
    return m_reference;
  }

  public Optional<Rotation2d> getEntryAngle() {
    return m_entryAngle;
  }

  public double getVelocity() {
    return m_velocity;
  }

  public Optional<Distance> getRotationRadius() {
    return m_rotationRadius;
  }

  public APTarget clone() {
    APTarget target = new APTarget(m_reference);
    target.m_velocity = m_velocity;
    target.m_entryAngle = m_entryAngle;
    target.m_rotationRadius = m_rotationRadius;
    return target;
  }

  public APTarget withoutEntryAngle() {
    APTarget target = new APTarget(m_reference);
    target.m_velocity = m_velocity;
    target.m_rotationRadius = m_rotationRadius;
    return target;
  }
}
