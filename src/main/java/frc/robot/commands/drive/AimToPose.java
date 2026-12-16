package frc.robot.commands.drive;

import java.util.Set;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.Units;
import org.wpilib.command3.Command;
import frc.robot.RobotContainer;
import frc.robot.Constants.TuningConstants;
import frc.robot.subsystems.drive.DrivetrainS;
import frc.robot.utils.GeomUtil;
import frc.robot.utils.LoggableTunedNumber;
import frc.robot.utils.drive.DriveConstants;

import java.util.Optional;
import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;

import com.pathplanner.lib.controllers.PPHolonomicDriveController;

public class AimToPose implements Command {

	@Override
	public String name() { return "AimToPose"; }

	@Override
	public Set<Mechanism> requirements() { return Set.of(DrivetrainS.headingFeedback); }

	@Override
	public void run(Coroutine c) {
		reset();
		while (true) {
			update();
			c.yield();
		}
	}

	private final DrivetrainS drive;
	private final Supplier<Pose2d> poseSupplier;
	private final GeomUtil.ApproachDirection approachDirection;
	private final ProfiledPIDController thetaController;
	// Allow live updating via LoggableTunedNumbers
	private static final LoggableTunedNumber thetaKp = new LoggableTunedNumber(
			"AimToPose/ThetaKp", 2.5, TuningConstants.isTuningMacros);
	private static final LoggableTunedNumber thetaKd = new LoggableTunedNumber(
			"AimToPose/ThetaKd", 0, TuningConstants.isTuningMacros);
	private static final LoggableTunedNumber thetaMaxVelocitySlow = new LoggableTunedNumber(
			"AimToPose/ThetaMaxVelocitySlow", Units.degreesToRadians(180.0), TuningConstants.isTuningMacros);
	private static final LoggableTunedNumber thetaTolerance = new LoggableTunedNumber(
			"AimToPose/ThetaTolerance", Units.degreesToRadians(1.0), TuningConstants.isTuningMacros);

	/** Aims to the specified pose under full software control. */
	public AimToPose(DrivetrainS drive, Pose2d pose) {
		this(drive, () -> pose, GeomUtil.ApproachDirection.BACK);
	}

	/** Aims to the specified pose under full software control. */
	public AimToPose(DrivetrainS drive, Supplier<Pose2d> poseSupplier) {
		this(drive, poseSupplier, GeomUtil.ApproachDirection.BACK);
	}

	/** Aims to the specified pose under full software control using the requested approach direction. */
	public AimToPose(DrivetrainS drive, Supplier<Pose2d> poseSupplier, GeomUtil.ApproachDirection approachDirection) {
		this.drive = drive;
		this.poseSupplier = poseSupplier;
		this.approachDirection = approachDirection;
		thetaController = new ProfiledPIDController(thetaKp.get(), 0, thetaKd.get(),
				new TrapezoidProfile.Constraints(thetaMaxVelocitySlow.get(), 25), .02);
		thetaController.enableContinuousInput(-Math.PI, Math.PI);
	}

	private void reset() {
		// Reset the controller
		Pose2d currentPose = drive.getLookAheadPose();
		thetaController.reset(currentPose.getRotation().getRadians(),
				drive.getFieldVelocity().dtheta);
		drive.changeDeadband(.02); // Make sure the commands aren't trying to move tiny movements when the drivetrain won't allow it
		RobotContainer.currentPath = "AIMTOPOSE";
	}

	private void update() {
		// Update from tunable numbers
		LoggableTunedNumber.ifChanged(hashCode(), () -> {
			thetaController.setP(thetaKp.get());
			thetaController.setD(thetaKd.get());
			thetaController.setConstraints(new TrapezoidProfile.Constraints(
					thetaMaxVelocitySlow.get(), 25));
			thetaController.setTolerance(thetaTolerance.get());
		}, thetaKp, thetaKd, thetaMaxVelocitySlow, thetaTolerance);
		RobotContainer.currentPath = "AIMTOPOSE";
		//set Chassis to be aimed at it.
		double targetAngle = GeomUtil.closerAngleToZero(GeomUtil
				.rotationFromCurrentToTarget(drive.getLookAheadPose().getTranslation(),
						poseSupplier.get().getTranslation(),
						approachDirection));// in deg
		Rotation2d target = Rotation2d.fromDegrees(targetAngle);
		Logger.recordOutput("Drive/HeadingController/CurrentP", thetaController.getP());
		Rotation2d currentRotation = drive.getLookAheadPose().getRotation();
		Logger.recordOutput("Drive/HeadingController/TargetAngle", target);
		Logger.recordOutput("Drive/HeadingController/CurrentRotation", currentRotation);
		RobotContainer.angleOverrider = Optional.of(target);
		double thetaVelocity = thetaController.getSetpoint().velocity
				+ thetaController.calculate(currentRotation.getRadians(),
						target.getRadians()); //Go to target rotation using FF.
		Logger.recordOutput("Drive/HeadingController/ThetaVelocity", thetaVelocity);
		PPHolonomicDriveController.overrideRotationFeedback(() -> thetaVelocity);
		RobotContainer.angularSpeed = thetaVelocity;

	}

	@Override
	public void onExit() {
		RobotContainer.currentPath = "";
		RobotContainer.angleOverrider = Optional.empty();
		PPHolonomicDriveController.clearRotationFeedbackOverride();
		RobotContainer.angularSpeed = 0;
		drive.changeDeadband(DriveConstants.DriverConstants.kDeadband); // Go back to normal deadband
		//drive.stopModules();
	}
}
