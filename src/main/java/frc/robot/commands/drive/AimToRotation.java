package frc.robot.commands.drive;

import java.util.Set;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.filter.MedianFilter;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.Units;
import org.wpilib.command3.Command;
import frc.robot.Constants.TuningConstants;
import frc.robot.RobotContainer;
import frc.robot.subsystems.drive.DrivetrainS;
import frc.robot.utils.LoggableTunedNumber;
import frc.robot.utils.GeomUtil.ApproachDirection;
import frc.robot.utils.drive.DriveConstants;
import frc.robot.utils.GeomUtil;

import java.util.Optional;
import java.util.function.Supplier;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathConstraints;

public class AimToRotation implements Command {

	@Override
	public String name() { return "AimToRotation"; }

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

	private static final LoggableTunedNumber kP = new LoggableTunedNumber("HeadingController/kP", 6, TuningConstants.isTuningMacros);
	private static final LoggableTunedNumber kD = new LoggableTunedNumber("HeadingController/kD", .2, TuningConstants.isTuningMacros);
	private static final LoggableTunedNumber toleranceDegrees = new LoggableTunedNumber(
			"HeadingController/ToleranceDegrees",2.0, TuningConstants.isTuningMacros);
	private static final LoggableTunedNumber toleranceMinSpeed = new LoggableTunedNumber("HeadingController/MinRadPerSec",0.25, TuningConstants.isTuningMacros);
	private final ProfiledPIDController controller;
	private final Supplier<Rotation2d> goalHeadingSupplier;
	private final MedianFilter filter;
	private final DrivetrainS drive;
	private double output = 0;
	/**
	 * Aim the robot at a specific pose2d
	 * @param goalPose
	 * @param approachDirection
	 * @param drive
	 */
	public AimToRotation(Supplier<Pose2d> goalPose, ApproachDirection approachDirection, DrivetrainS drive, PathConstraints constraints) {
		this(() -> GeomUtil.rotationFromCurrentToTarget(
			drive.getLookAheadPose().getTranslation(),
			goalPose.get().getTranslation(), // Fixed: Call goalPose.get() to retrieve the Pose2d
			approachDirection
		), drive,constraints);
	}
	/**
	 * Aim the robot at a specific pose2d
	 * @param goalPose
	 * @param drive
	 */
	public AimToRotation(Pose2d goalPose, ApproachDirection approachDirection, DrivetrainS drive) {
		this(() -> GeomUtil.rotationFromCurrentToTarget(
			drive.getLookAheadPose().getTranslation(),
			goalPose.getTranslation(),
			approachDirection
		), drive, DriveConstants.pathConstraints);
	}
	/**
	 * Aim the robot at a specific heading (tell the robot to go to x rotation)
	 * @param goalHeading
	 * @param drive
	 */
	public AimToRotation(Rotation2d goalHeading, DrivetrainS drive) {
		this(() -> goalHeading, drive, DriveConstants.pathConstraints);
	}
	/**
	 * Aim the robot at a specific heading (tell the robot to go to x rotation)
	 * @param goalHeading
	 * @param drive
	 * @param constraints
	 */
	public AimToRotation(Supplier<Rotation2d> goalHeadingSupplier, DrivetrainS drive, PathConstraints constraints) {
		controller = new ProfiledPIDController(
				kP.get(),
				0,
				kD.get(),
				new TrapezoidProfile.Constraints(constraints.maxAngularVelocityRadPerSec(), constraints.maxAngularAccelerationRadPerSecSq()),
				.02);
		controller.enableContinuousInput(-Math.PI, Math.PI);
		controller.setTolerance(Units.degreesToRadians(toleranceDegrees.get()));
		this.goalHeadingSupplier = goalHeadingSupplier;
		this.drive = drive;
		this.filter = new MedianFilter(5);

	}
	public void updateConstraints(PathConstraints constraints) {
		controller.setConstraints(new TrapezoidProfile.Constraints(constraints.maxAngularVelocityRadPerSec(), constraints.maxAngularAccelerationRadPerSecSq()));
	}
	private double getOutput(){
		return output;
	}
	public void update() {
		// Update controller
		controller.setPID(kP.get(), 0, kD.get());
		controller.setTolerance(Units.degreesToRadians(toleranceDegrees.get()));
		double targetRads = filter.calculate(goalHeadingSupplier.get().getRadians());
		RobotContainer.angleOverrider = Optional.of(new Rotation2d(targetRads));
		output = controller.calculate(
				drive.getLookAheadPose().getRotation().getRadians(),
				targetRads);
		Logger.recordOutput("Drive/HeadingController/HeadingGoal", targetRads);
		Logger.recordOutput("Drive/HeadingController/Output Rad/s Before Deadband", output);
		Logger.recordOutput("Drive/HeadingController/HeadingError", controller.getPositionError());
		if (Math.abs(output) < toleranceMinSpeed.get()){
			output = 0;
		}
		Logger.recordOutput("Drive/HeadingController/Output Rad/s After Deadband", output);

		PPHolonomicDriveController.overrideRotationFeedback(this::getOutput);
		RobotContainer.angularSpeed = output;
	}

	/** Returns true if within tolerance of aiming at speaker */
	@AutoLogOutput(key = "Drive/HeadingController/AtGoal")
	public boolean atGoal() {
		return controller.atGoal();
	}
	public void reset() {
		filter.reset();
		controller.reset(drive.getLookAheadPose().getRotation().getRadians(), drive.getFieldVelocity().dtheta);
		RobotContainer.currentPath = "AIMTOROTATION";
	}
	@Override
	public void onExit() {
		RobotContainer.currentPath = "";
		RobotContainer.angleOverrider = Optional.empty();
		RobotContainer.angularSpeed = 0;
		PPHolonomicDriveController.clearRotationFeedbackOverride();
	}

}