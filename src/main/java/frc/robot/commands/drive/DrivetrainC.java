package frc.robot.commands.drive;

import java.util.Set;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import java.util.function.Function;

import org.littletonrobotics.junction.Logger;

import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.command3.Command;
import frc.robot.Constants.TuningConstants;
import frc.robot.Robot;
import frc.robot.RobotContainer;
import frc.robot.subsystems.drive.DrivetrainS;
import frc.robot.utils.LoggableTunedNumber;
import frc.robot.utils.GeomUtil;
import frc.robot.utils.drive.DriveConstants;
import frc.robot.utils.drive.TunedJoystick;
import frc.robot.utils.drive.TunedJoystick.ResponseCurve;

public class DrivetrainC implements Command {
	private final Set<Mechanism> requirements;

	@Override
	public String name() { return "DrivetrainC"; }

	@Override
	public Set<Mechanism> requirements() { return requirements; }

	@Override
	public void run(Coroutine c) {
		while (true) {
			update();
			c.yield();
		}
	}

	public ChassisVelocities chassisSpeeds;
	private final DrivetrainS drivetrainS;
	private final TunedJoystick controller;
	static final LoggableTunedNumber translationalResponseCurve = new LoggableTunedNumber(
			"Drive/Translational Response Curve Exponent",
			DriveConstants.DriverConstants.translationalResponseCurveExponent, TuningConstants.isTuningDrivetrain);
	static final LoggableTunedNumber rotationalResponseCurve = new LoggableTunedNumber(
			"Drive/Rotational Response Curve Exponent", DriveConstants.DriverConstants.rotationalResponseCurveExponent,
			TuningConstants.isTuningDrivetrain);
	static final LoggableTunedNumber deadzone = new LoggableTunedNumber("Drive/Deadzone",
			DriveConstants.DriverConstants.kDeadband, TuningConstants.isTuningDrivetrain);
	static final LoggableTunedNumber rotationalSpeedMaxPercentage = new LoggableTunedNumber(
			"Drive/RotationalSpeedMaxPercentage", .75, TuningConstants.isTuningDrivetrain);
	private Function<Double, Double> translationalCurve = ResponseCurve.QUADRATIC;
	private Function<Double, Double> rotationalCurve = ResponseCurve.SOFT;

	private final java.util.function.UnaryOperator<ChassisVelocities> assist;

    public DrivetrainC(DrivetrainS drive) {
        this(drive, java.util.function.UnaryOperator.identity());
    }

    public DrivetrainC(DrivetrainS drivetrainS, java.util.function.UnaryOperator<ChassisVelocities> assist) {
        this.assist = assist;
        this.drivetrainS = drivetrainS;
		controller = new TunedJoystick(RobotContainer.driver);
		controller.setDeadzone(deadzone.get());
		requirements = Set.of(drivetrainS);

	}

	public void update() {

		// update the curves
		LoggableTunedNumber.ifChanged(hashCode(), () -> {
			translationalCurve = val -> Math.pow(val, translationalResponseCurve.get());
			rotationalCurve = val -> Math.pow(val, rotationalResponseCurve.get());
		}, translationalResponseCurve, rotationalResponseCurve);
		// Update the deadzone
		LoggableTunedNumber.ifChanged(hashCode(), () -> {
			controller.setDeadzone(deadzone.get());
		}, deadzone);
		if (!RobotContainer.userDrive) return;

		// NI Xbox axes are right/back positive. WPILib uses forward/left and CCW positive.
		double xSpeed = -controller.getLeftY(translationalCurve) * DriveConstants.kMaxSpeedMetersPerSecond;
		double ySpeed = -controller.getLeftX(translationalCurve) * DriveConstants.kMaxSpeedMetersPerSecond;
		boolean tank = DriveConstants.driveType == DriveConstants.DriveTrainType.TANK;
		double turnLimit = tank ? DriveConstants.kMaxSpeedMetersPerSecond
				: DriveConstants.kMaxTurningSpeedRadPerSec * rotationalSpeedMaxPercentage.get();
		double turningSpeed = -controller.getRightX(rotationalCurve) * turnLimit;
		if (RobotContainer.angularSpeed != 0 || RobotContainer.angleOverrider.isPresent()
				|| RobotContainer.withinLineTolerance) {
			turningSpeed = RobotContainer.angularSpeed;
		}

		if (DriveConstants.fieldOriented && !tank) {
			if (Robot.isRed) {
				xSpeed = -xSpeed;
				ySpeed = -ySpeed;
			}
			chassisSpeeds = new ChassisVelocities(xSpeed + RobotContainer.xSpeed,
					ySpeed + RobotContainer.ySpeed, turningSpeed).toRobotRelative(drivetrainS.getRotation2d());
		} else {
			chassisSpeeds = new ChassisVelocities(xSpeed, tank ? 0 : ySpeed, turningSpeed);
		}

		chassisSpeeds = assist.apply(chassisSpeeds);
		if (DriveConstants.autoAvoidance) chassisSpeeds = GeomUtil.avoidRobots(chassisSpeeds);
		if (tank) chassisSpeeds.vy = 0;
		if (chassisSpeeds.vx == 0 && chassisSpeeds.vy == 0 && chassisSpeeds.omega == 0) {
			drivetrainS.stopModules();
		} else {
			drivetrainS.setChassisVelocities(chassisSpeeds);
		}
		Logger.recordOutput("Controller/autoAvoidance", DriveConstants.autoAvoidance);
		Logger.recordOutput("Controller/SetTurn", chassisSpeeds.omega);
		Logger.recordOutput("Controller/SetX", xSpeed);
		Logger.recordOutput("Controller/SetY", ySpeed);
	}

	@Override
	public void onExit() {
		drivetrainS.stopModules();
	}
}
