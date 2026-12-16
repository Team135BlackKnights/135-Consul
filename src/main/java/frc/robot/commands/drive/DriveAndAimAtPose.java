package frc.robot.commands.drive;

import java.util.Set;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import java.util.Optional;
import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;

import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.Units;
import org.wpilib.command3.Command;
import frc.robot.RobotContainer;
import frc.robot.Constants.TuningConstants;
import frc.robot.subsystems.drive.DrivetrainS;
import frc.robot.utils.GeomUtil;
import frc.robot.utils.LoggableTunedNumber;
import frc.robot.utils.drive.DriveConstants;

/**
 * Aims AT a pose, while driving to it. Only takes a
 */
public class DriveAndAimAtPose implements Command {
	private final Set<Mechanism> requirements;

	@Override
	public String name() { return "DriveAndAimAtPose"; }

	@Override
	public Set<Mechanism> requirements() { return requirements; }

	@Override
	public void run(Coroutine c) {
		reset();
		while (true) {
			update();
			if (isFinished) return;
			c.yield();
		}
	}

	private final DrivetrainS drive;
	private final Supplier<Translation2d> poseSupplier;
	private final ProfiledPIDController driveController;
	private final ProfiledPIDController thetaController;
	private boolean isFinished = false;
	private Translation2d lastSetpointTranslation;
	private double driveErrorAbs;
	private final boolean overrideUserControl;
	private final LoggableTunedNumber
	driveKp = new LoggableTunedNumber("AimToPose/driveKp", 5, TuningConstants.isTuningMacros),
	driveKd = new LoggableTunedNumber("AimToPose/driveKd", 3, TuningConstants.isTuningMacros),
	driveTolerance = new LoggableTunedNumber("AimToPose/driveTolerance", .015, TuningConstants.isTuningMacros),
	maxThetaSpeed = new LoggableTunedNumber("AimToPose/maxThetaSpeed", Math.PI*2, TuningConstants.isTuningMacros),
	thetaKp = new LoggableTunedNumber("AimToPose/thetaKp", 5, TuningConstants.isTuningMacros),
	thetaKd = new LoggableTunedNumber("AimToPose/thetaKd", 5, TuningConstants.isTuningMacros),
	thetaTolerance = new LoggableTunedNumber("AimToPose/thetaTolerance", Units.degreesToRadians(1), TuningConstants.isTuningMacros),
	ffMaxRadius = new LoggableTunedNumber("AimToPose/ffMaxRadius", 2, TuningConstants.isTuningMacros),
	ffMinRadius = new LoggableTunedNumber("AimToPose/ffMinRadius", .125, TuningConstants.isTuningMacros);

	public DriveAndAimAtPose(DrivetrainS drive,
			Supplier<Translation2d> poseSupplier, double givenMaxVelocity,
			boolean overrideUserControl) {
		this.drive = drive;
		this.poseSupplier = poseSupplier;
		this.driveController = new ProfiledPIDController(0.0, 0.0, 0.0,
				new TrapezoidProfile.Constraints(givenMaxVelocity,
						DriveConstants.maxTranslationalAcceleration.get()));
		this.thetaController = new ProfiledPIDController(0.0, 0.0, 0.0,
				new TrapezoidProfile.Constraints(maxThetaSpeed.get(),
						DriveConstants.maxRotationalAcceleration.get()));
		this.thetaController.enableContinuousInput(-Math.PI, Math.PI);
		this.overrideUserControl = overrideUserControl;
		requirements = Set.of(drive);
	}

	public void updateConstraints(double givenMaxVelocity) {
		driveController
				.setConstraints(new TrapezoidProfile.Constraints(givenMaxVelocity,
						DriveConstants.maxTranslationalAcceleration.get()));
	}

	private void reset() {
		var currentPose = drive.getLookAheadPose();
		driveController.reset(
				currentPose.getTranslation().getDistance(poseSupplier.get()),
				Math.min( //get our CURRENT speed, and rotate it by our actual position.
						0.0,
						-new Translation2d(drive.getFieldVelocity().dx,
								drive.getFieldVelocity().dy)
										.rotateBy(poseSupplier.get()
												.minus(drive.getLookAheadPose().getTranslation())
												.getAngle().orElse(Rotation2d.ZERO).unaryMinus())
										.getX()));
		lastSetpointTranslation = drive.getLookAheadPose().getTranslation();
		thetaController.reset(currentPose.getRotation().getRadians(),
				drive.getFieldVelocity().dtheta);
		if (overrideUserControl)
			RobotContainer.userDrive = false; //stop user control
		isFinished = false;
	}

	private void update() {
		var currentPose = drive.getLookAheadPose();
		var targetPose = poseSupplier.get();
		LoggableTunedNumber.ifChanged(hashCode(), () -> {
			driveController.setP(driveKp.get());
			driveController.setD(driveKd.get());
			driveController.setTolerance(driveTolerance.get());
			thetaController.setP(thetaKp.get());
			thetaController.setD(thetaKd.get());
			thetaController.setTolerance(thetaTolerance.get());
		}, driveKp, driveKd, driveTolerance, thetaKp, thetaKd, thetaTolerance);
		double currentDistance = currentPose.getTranslation()
				.getDistance(poseSupplier.get());
		//how fast should we be moving relative to distance? use circles based off relative distances to figure that out.
		double ffScaler = frc.robot.utils.maths.CommonMath.clamp((currentDistance - ffMinRadius.get())
				/ (ffMaxRadius.get() - ffMinRadius.get()), 0.0, 1.0);
		driveErrorAbs = currentDistance;
		driveController.reset(lastSetpointTranslation.getDistance(targetPose),
				driveController.getSetpoint().velocity);
		double driveVelocityScalar = driveController.getSetpoint().velocity
				* ffScaler + driveController.calculate(driveErrorAbs, 0.0); //Go to error of zero from wanted pose, using ff
		if (currentDistance < driveController.getPositionTolerance())
			driveVelocityScalar = 0.0; //if there, STOP.
		lastSetpointTranslation = new Pose2d(targetPose,
				currentPose.getTranslation().minus(targetPose).getAngle().orElse(Rotation2d.ZERO))
						.transformBy(GeomUtil.translationToTransform(
								driveController.getSetpoint().position, 0.0))
						.getTranslation();
		double targetAngle = GeomUtil.closerAngleToZero(GeomUtil
				.rotationFromCurrentToTarget(currentPose.getTranslation(),
						poseSupplier.get(), GeomUtil.ApproachDirection.FRONT));
		//targetAngle += Units.degreesToRadians(VisionConstants.DriveToAITargetKError.get()); //Add/subtract from this for any tweaking from where camera placed for actual robot error
		Rotation2d currentRotation = currentPose.getRotation();
		Logger.recordOutput("Drive/RotateAndDriveToPose/TargetAngle", targetAngle);
		Logger.recordOutput("Drive/RotateAndDriveToPose/CurrentRotation",
				currentRotation);
		RobotContainer.angleOverrider = Optional.of(new Rotation2d(targetAngle));
		double thetaVelocity = thetaController.getSetpoint().velocity
				+ thetaController.calculate(currentRotation.getRadians(),
						targetAngle); //Go to target rotation using FF.
		// Set the chassis speeds
		// Command speeds
		var driveVelocity = new Pose2d(new Translation2d(),
				currentPose.getTranslation().minus(targetPose).getAngle().orElse(Rotation2d.ZERO))
						.transformBy(GeomUtil
								.translationToTransform(driveVelocityScalar, 0.0))
						.getTranslation(); //Calculate X and Y speeds from driveVelocity scalar.
		ChassisVelocities speeds = frc.robot.utils.drive.ChassisVelocityUtil.fromFieldRelative(driveVelocity.getX(),
				driveVelocity.getY(), thetaVelocity, currentPose.getRotation());
		drive.setChassisVelocities(speeds); //assert that we are relative to the current pose
		// Log data for debugging
		Logger.recordOutput("Drive/RotateAndDriveToPose/DriveError", driveErrorAbs);
		Logger.recordOutput("Drive/RotateAndDriveToPose/DriveSpeed",
				driveVelocityScalar);
		Logger.recordOutput("Drive/RotateAndDriveToPose/ThetaError",
				thetaController.getPositionError());
		Logger.recordOutput("Drive/RotateAndDriveToPose/ThetaSpeed", thetaVelocity);
		// Check if both drive and rotation are at their goals
		if (driveController.atGoal() && thetaController.atGoal()) {
			isFinished = true;
		}
	}

	@Override
	public void onExit() {
		System.out.println("DriveAndAimToPose ended");
		//force angle rider to be empty
		RobotContainer.angleOverrider = Optional.empty();
		if (overrideUserControl)
			RobotContainer.userDrive = true; //give user control
		drive.stopModules();
	}
}
