package frc.robot.utils.autopilot;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Rotations;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;

public class APProfile {
  protected APConstraints constraints;
  protected Distance errorXY;
  protected Angle errorTheta;
  protected Distance beelineRadius;

  public APProfile(APConstraints constraints) {
    this.constraints = constraints;
    errorXY = Meters.of(0);
    errorTheta = Rotations.of(0);
    beelineRadius = Meters.of(0);
  }

  public APProfile withErrorXY(Distance errorXY) {
    this.errorXY = errorXY;
    return this;
  }

  public APProfile withErrorTheta(Angle errorTheta) {
    this.errorTheta = errorTheta;
    return this;
  }

  public APProfile withConstraints(APConstraints constraints) {
    this.constraints = constraints;
    return this;
  }

  public APProfile withBeelineRadius(Distance beelineRadius) {
    this.beelineRadius = beelineRadius;
    return this;
  }

  public Distance getErrorXY() {
    return errorXY;
  }

  public Angle getErrorTheta() {
    return errorTheta;
  }

  public APConstraints getConstraints() {
    return constraints;
  }

  public Distance getBeelineRadius() {
    return beelineRadius;
  }
}
