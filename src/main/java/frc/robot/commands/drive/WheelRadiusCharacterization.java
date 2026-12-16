package frc.robot.commands.drive;

import java.util.Set;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.filter.SlewRateLimiter;
import org.wpilib.math.util.Units;
import org.wpilib.command3.Command;
import frc.robot.Constants.TuningConstants;
import frc.robot.RobotContainer;
import frc.robot.subsystems.drive.DrivetrainS;
import frc.robot.utils.LoggableTunedNumber;
import frc.robot.utils.drive.DriveConstants;

import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

public class WheelRadiusCharacterization implements Command {
	private final Set<Mechanism> requirements;

	@Override
	public String name() { return "WheelRadiusCharacterization"; }

	@Override
	public Set<Mechanism> requirements() { return requirements; }

	@Override
	public void run(Coroutine c) {
		reset();
		while (true) {
			update();
			c.yield();
		}
	}

  private static LoggableTunedNumber characterizationSpeed =
      new LoggableTunedNumber("WheelRadiusCharacterization/SpeedRadsPerSec", 0.25, TuningConstants.isTuningCharacterization);
  private static final DoubleSupplier gyroYawRadsSupplier =
      () -> RobotContainer.drivetrainS.getPose().getRotation().getRadians();

  public enum Direction {
    CLOCKWISE(-1),
    COUNTER_CLOCKWISE(1);

    private final int value;
    Direction(int value) {
        this.value = value;
    }

    public int getValue() {
       return value;
    }
  }

  private final DrivetrainS drive;
  private final Direction omegaDirection;
  private final SlewRateLimiter omegaLimiter = new SlewRateLimiter(1.0);

  private double lastGyroYawRads = 0.0;
  private double accumGyroYawRads = 0.0;

  private double[] startWheelPositions;

  private double currentEffectiveWheelRadius = 0.0;

  public WheelRadiusCharacterization(DrivetrainS drive, Direction omegaDirection) {
    this.drive = drive;
    this.omegaDirection = omegaDirection;
    requirements = Set.of(drive);
  }

  private void reset() {
    // Reset
    lastGyroYawRads = gyroYawRadsSupplier.getAsDouble();
    accumGyroYawRads = 0.0;

    startWheelPositions = drive.getWheelRadiusCharacterizationPosition();

    omegaLimiter.reset(0);
  }

  private void update() {
    // Run drive at velocity
    drive.runWheelRadiusCharacterization(
        omegaLimiter.calculate(omegaDirection.value * characterizationSpeed.get()));

    // Get yaw and wheel positions
    accumGyroYawRads += MathUtil.angleModulus(gyroYawRadsSupplier.getAsDouble() - lastGyroYawRads);
    lastGyroYawRads = gyroYawRadsSupplier.getAsDouble();
    double averageWheelPosition = 0.0;
    double[] wheelPositions = drive.getWheelRadiusCharacterizationPosition();
    for (int i = 0; i < wheelPositions.length; i++) {
      averageWheelPosition += Math.abs(wheelPositions[i] - startWheelPositions[i]);
    }
    averageWheelPosition /= wheelPositions.length;

    currentEffectiveWheelRadius = (accumGyroYawRads * DriveConstants.kDriveBaseRadius) / averageWheelPosition;
    Logger.recordOutput("Drive/RadiusCharacterization/DrivePosition", averageWheelPosition);
    Logger.recordOutput("Drive/RadiusCharacterization/AccumGyroYawRads", accumGyroYawRads);
    Logger.recordOutput(
        "Drive/RadiusCharacterization/CurrentWheelRadiusInches",
        Units.metersToInches(currentEffectiveWheelRadius));
  }

  @Override
	public void onExit() {
    drive.stopModules();
    if (Math.abs(accumGyroYawRads) <= Math.PI * 2.0) {
      System.out.println("Not enough data for characterization");
    } else {
      System.out.println(
          "Effective Wheel Radius: "
              + Units.metersToInches(currentEffectiveWheelRadius)
              + " inches");
    }
  }
}