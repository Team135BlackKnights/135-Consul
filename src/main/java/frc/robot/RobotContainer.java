// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.
package frc.robot;

import frc.robot.Constants.Mode;
import frc.robot.commands.FeedForwardCharacterization;
import frc.robot.commands.StaticCharacterization;
import frc.robot.commands.state_space.DoubleJointedArmC;
import frc.robot.commands.state_space.ElevatorC;
import frc.robot.commands.state_space.SingleJointedArmC;
import frc.robot.commands.state_space.FlywheelC;
import frc.robot.subsystems.state_space.DoubleJointedArm.DoubleJointedArmIO;
import frc.robot.subsystems.state_space.DoubleJointedArm.DoubleJointedArmIOSim;
import frc.robot.subsystems.state_space.DoubleJointedArm.DoubleJointedArmIOTalon;
import frc.robot.subsystems.state_space.DoubleJointedArm.DoubleJointedArmS;
import frc.robot.subsystems.state_space.DoubleJointedArm.ArmEncoder.DoubleJointedArmArmEncoderIO;
import frc.robot.subsystems.state_space.DoubleJointedArm.ArmEncoder.DoubleJointedArmArmEncoderIOCANCoder;
import frc.robot.subsystems.state_space.DoubleJointedArm.ArmEncoder.DoubleJointedArmArmEncoderIODutyCycle;
import frc.robot.subsystems.state_space.DoubleJointedArm.ArmEncoder.DoubleJointedArmArmEncoderIOThriftyAbsolute;
import frc.robot.subsystems.state_space.DoubleJointedArm.ElbowEncoder.DoubleJointedArmElbowEncoderIO;
import frc.robot.subsystems.state_space.DoubleJointedArm.ElbowEncoder.DoubleJointedArmElbowEncoderIOCANCoder;
import frc.robot.subsystems.state_space.DoubleJointedArm.ElbowEncoder.DoubleJointedArmElbowEncoderIODutyCycle;
import frc.robot.subsystems.state_space.DoubleJointedArm.ElbowEncoder.DoubleJointedArmElbowEncoderIOThriftyAbsolute;
import frc.robot.subsystems.state_space.Elevator.ElevatorIO;
import frc.robot.subsystems.state_space.Elevator.ElevatorIOSim;
import frc.robot.subsystems.state_space.Elevator.ElevatorIOSpark;
import frc.robot.subsystems.state_space.Elevator.ElevatorIOTalon;
import frc.robot.subsystems.state_space.Elevator.ElevatorS;
import frc.robot.subsystems.state_space.Elevator.Encoder.ElevatorEncoderIO;
import frc.robot.subsystems.state_space.Elevator.Encoder.ElevatorEncoderIOCANCoder;
import frc.robot.subsystems.state_space.Elevator.Encoder.ElevatorEncoderIODutyCycle;
import frc.robot.subsystems.state_space.Elevator.Encoder.ElevatorEncoderIOREVAbsolute;
import frc.robot.subsystems.state_space.Elevator.Encoder.ElevatorEncoderIOThriftyAbsolute;
import frc.robot.subsystems.state_space.Flywheel.FlywheelIO;
import frc.robot.subsystems.state_space.Flywheel.FlywheelIOSim;
import frc.robot.subsystems.state_space.Flywheel.FlywheelIOSpark;
import frc.robot.subsystems.state_space.Flywheel.FlywheelIOTalon;
import frc.robot.subsystems.state_space.Flywheel.FlywheelS;
import frc.robot.subsystems.state_space.Flywheel.Encoder.FlywheelEncoderIO;
import frc.robot.subsystems.state_space.Flywheel.Encoder.FlywheelEncoderIOCANCoder;
import frc.robot.subsystems.state_space.Flywheel.Encoder.FlywheelEncoderIODutyCycle;
import frc.robot.subsystems.state_space.Flywheel.Encoder.FlywheelEncoderIOREVAbsolute;
import frc.robot.subsystems.state_space.Flywheel.Encoder.FlywheelEncoderIOThriftyAbsolute;
import frc.robot.subsystems.state_space.SingleJointedArm.SingleJointedArmIO;
import frc.robot.subsystems.state_space.SingleJointedArm.SingleJointedArmIOSim;
import frc.robot.subsystems.state_space.SingleJointedArm.SingleJointedArmIOSpark;
import frc.robot.subsystems.state_space.SingleJointedArm.SingleJointedArmIOTalon;
import frc.robot.subsystems.state_space.SingleJointedArm.SingleJointedArmS;
import frc.robot.subsystems.state_space.SingleJointedArm.Encoder.SingleJointedArmEncoderIO;
import frc.robot.subsystems.state_space.SingleJointedArm.Encoder.SingleJointedArmEncoderIOCANCoder;
import frc.robot.subsystems.state_space.SingleJointedArm.Encoder.SingleJointedArmEncoderIODutyCycle;
import frc.robot.subsystems.state_space.SingleJointedArm.Encoder.SingleJointedArmEncoderIOREVAbsolute;
import frc.robot.subsystems.state_space.SingleJointedArm.Encoder.SingleJointedArmEncoderIOThriftyAbsolute;
import com.revrobotics.spark.SparkBase;
import frc.robot.utils.state_space.StateSpaceConstants;
import frc.robot.commands.drive.DrivetrainC;
import frc.robot.commands.drive.WheelRadiusCharacterization;
import frc.robot.subsystems.SubsystemChecker;
import frc.robot.subsystems.drive.DrivetrainS;
import frc.robot.subsystems.drive.FastSwerve.Swerve;
import frc.robot.subsystems.drive.Mecanum.Mecanum;
import frc.robot.subsystems.drive.Mecanum.MecanumIO;
import frc.robot.subsystems.drive.Mecanum.MecanumIOSim;
import frc.robot.subsystems.drive.Mecanum.MecanumIOSparkBase;
import frc.robot.subsystems.drive.Mecanum.MecanumIOTalonFX;
import frc.robot.subsystems.drive.FastSwerve.ModuleIO;
import frc.robot.subsystems.drive.FastSwerve.ModuleIOKrakenFOC;
import frc.robot.subsystems.drive.FastSwerve.ModuleIOKrakenFOCShifting;
import frc.robot.subsystems.drive.FastSwerve.ModuleIOKrakenFOCWithThrifty;
import frc.robot.subsystems.drive.FastSwerve.ModuleIOSim;
import frc.robot.subsystems.drive.FastSwerve.ModuleIOSparkBase;
import frc.robot.subsystems.drive.Tank.TankIO;
import frc.robot.subsystems.drive.Tank.TankIOSim;
import frc.robot.subsystems.drive.Tank.TankIOSparkBase;
import frc.robot.subsystems.drive.Tank.TankIOTalonFX;
import frc.robot.subsystems.drive.Tank.Tank;
import frc.robot.utils.CompetitionFieldUtils.Simulation.AIRobotInSimulation;
import frc.robot.utils.CompetitionFieldUtils.Simulation.MecanumDriveSimulation;
import frc.robot.utils.CompetitionFieldUtils.Simulation.Rebuilt2026FieldSimulation;
import frc.robot.utils.CompetitionFieldUtils.Simulation.TankDriveSimulation;
import frc.robot.utils.CompetitionFieldUtils.Simulation.drive.GyroSimulation;
import frc.robot.utils.CompetitionFieldUtils.Simulation.drive.Swerve.SwerveDriveSimulation;
import frc.robot.utils.CompetitionFieldUtils.Simulation.drive.Swerve.SwerveModuleSimulation;
import frc.robot.utils.drive.DriveConstants;
import frc.robot.utils.drive.LocalADStarAK;
import frc.robot.utils.drive.PathFinder;
import frc.robot.utils.drive.Sensors.GyroIO;
import frc.robot.utils.drive.Sensors.GyroIOPigeon2;
import frc.robot.utils.drive.Sensors.GyroIOSim;

import com.ctre.phoenix6.hardware.ParentDevice;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathfindingCommand;
import com.pathplanner.lib.pathfinding.Pathfinding;
import com.pathplanner.lib.util.PPLibTelemetry;


import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Collection;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.Set;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkChooser;

import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.FileVersionException;

import org.wpilib.util.Pair;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.DifferentialDriveKinematics;
import org.wpilib.math.kinematics.MecanumDriveKinematics;
import org.wpilib.driverstation.*;
import org.wpilib.system.Filesystem;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.InstantCommand;
import org.wpilib.command2.button.JoystickButton;
import org.wpilib.driverstation.NiDsXboxController;
import org.wpilib.command2.button.Trigger;
import frc.robot.Constants.TuningConstants;


import frc.robot.subsystems.drive.FastSwerve.Swerve.ModuleLimits;

import frc.robot.utils.DriverStationHID;
import frc.robot.utils.GeomUtil;
import frc.robot.utils.LoggableTunedNumber;

import frc.robot.utils.Touchboard.PosePlotterUtil;
import frc.robot.utils.Touchboard.TouchboardAutoFactory;
import frc.robot.utils.Touchboard.TouchboardAutoPlan;

/**
 * This code depends on WPILib 2025, Choreo 2025, PhotonLib 2025, Studica,
 * Phoenix-6 2025 (non-replay), REVLib 2025, URCL, GrappleLib 2025, AKit 2025,
 * and PathplannerLib 2025.
 * IT WILL NOT WORK WITHOUT ANY OF THESE!
 */
public class RobotContainer {
	// The robot's subsystems and commands are defined here...
	public static DrivetrainS drivetrainS;
	public static LocalADStarAK pathFinder = new LocalADStarAK();
	public static FlywheelS flywheelS;
	public static SingleJointedArmS armS;
	public static ElevatorS elevatorS;
	public static DoubleJointedArmS doubleJointedArmS;
	private final LoggedNetworkChooser<Command> autoChooser;
    private final Command motionWarmup;
    public void cancelWarmup() {
        if (motionWarmup.isScheduled()) motionWarmup.cancel();
    }
	public static final LoggableTunedNumber humanPlayerWaitTime = new LoggableTunedNumber(
			"AutoToggles/HumanPlayerWaitTime", .425, TuningConstants.isTuningMacros);
	// [Map<String,>,]
	public static TouchboardAutoFactory touchboardAutoFactory;
	public static NiDsXboxController driveController = new NiDsXboxController(0);
	public static NiDsXboxController manipController = new NiDsXboxController(1);
	public static DriverStationHID dsHIDHandler = new DriverStationHID(2);
	public static NiDsXboxController testingController = new NiDsXboxController(5);
	public static Optional<Rotation2d> angleOverrider = Optional.empty();
	public static double angularSpeed = 0;
	public static double xSpeed = 0;
	public static double ySpeed = 0;
	@AutoLogOutput(key = "SuperStructure/ScorePosition")
	static JoystickButton xButtonDrive = new JoystickButton(driveController, 3),
			yButtonDrive = new JoystickButton(driveController, 4), // used for Aim/Drive to pose
			bButtonDrive = new JoystickButton(driveController, 2),
			bButtonManip = new JoystickButton(manipController, 2),
			aButtonDrive = new JoystickButton(driveController, 1),
			aButtonManip = new JoystickButton(manipController, 1),
			xButtonManip = new JoystickButton(manipController, 3),
			yButtonManip = new JoystickButton(manipController, 4),
			aButtonTest = new JoystickButton(testingController, 1),
			bButtonTest = new JoystickButton(testingController, 2),
			xButtonTest = new JoystickButton(testingController, 3),
			yButtonTest = new JoystickButton(testingController, 4),
			leftBumperTest = new JoystickButton(testingController, 5),
			rightBumperTest = new JoystickButton(testingController, 6),
			selectButtonTest = new JoystickButton(testingController, 7),
			selectButtonManip = new JoystickButton(manipController, 7),
			startButtonTest = new JoystickButton(testingController, 8),
			startButtonDrive = new JoystickButton(driveController, 8),
			startButtonManip = new JoystickButton(manipController, 8),
			leftBumperManip = new JoystickButton(manipController, 5),
			leftBumperDrive = new JoystickButton(driveController, 5),
			rightBumperManip = new JoystickButton(manipController, 6),
			rightBumperDrive = new JoystickButton(driveController, 6),
			leftStickDrive = new JoystickButton(driveController, 9),
			rightStickDrive = new JoystickButton(driveController, 10);
	static Trigger driverPOVRight = new Trigger(() -> driveController.getHID().getPOV() == POVDirection.RIGHT);
	static Trigger testDPadUp = new Trigger(() -> testingController.getHID().getPOV() == POVDirection.UP);
	static Trigger testDPadDown = new Trigger(() -> testingController.getHID().getPOV() == POVDirection.DOWN);
	static Trigger manipRightTrigger = new Trigger(
			() -> (manipController.getRightTriggerAxis() > .25 && manipController.getRightTriggerAxis() < .75));
	static Trigger manipRightTriggerFull = new Trigger(() -> (manipController.getRightTriggerAxis() > .75));
	static Trigger driveRightTrigger = new Trigger(
			() -> (driveController.getRightTriggerAxis() > .25 && driveController.getRightTriggerAxis() < .75));
	static Trigger driveRightTriggerFull = new Trigger(() -> (driveController.getRightTriggerAxis() > .75));
	static Trigger manipLeftTrigger = new Trigger(
			() -> (manipController.getLeftTriggerAxis() > .25 && manipController.getLeftTriggerAxis() < .75));
	static Trigger manipLeftTriggerFull = new Trigger(() -> (manipController.getLeftTriggerAxis() > .75));
	static Trigger manipPOVUp = new Trigger(() -> manipController.getHID().getPOV() == POVDirection.UP);
	static Trigger driverPOVUp = new Trigger(() -> driveController.getHID().getPOV() == POVDirection.UP);
	static Trigger driverPOVDown = new Trigger(() -> driveController.getHID().getPOV() == POVDirection.DOWN);
	static Trigger driverPOVLeft = new Trigger(() -> driveController.getHID().getPOV() == POVDirection.LEFT);
	static Trigger manipPOVRight = new Trigger(() -> manipController.getHID().getPOV() == POVDirection.RIGHT);
	static Trigger manipPOVDown = new Trigger(() -> manipController.getHID().getPOV() == POVDirection.DOWN);
	static Trigger manipPOVLeft = new Trigger(() -> manipController.getHID().getPOV() == POVDirection.LEFT);
	static Trigger BranchOneScoreTrigger = new Trigger(() -> dsHIDHandler.getBranch1Button());
	static Trigger BranchTwoScoreTrigger = new Trigger(() -> dsHIDHandler.getBranch2Button());
	static Trigger BranchThreeScoreTrigger = new Trigger(() -> dsHIDHandler.getBranch3Button());
	static Trigger BranchFourScoreTrigger = new Trigger(() -> dsHIDHandler.getBranch4Button());
	static Trigger BranchFiveScoreTrigger = new Trigger(() -> dsHIDHandler.getBranch5Button());
	static Trigger BranchSixScoreTrigger = new Trigger(() -> dsHIDHandler.getBranch6Button());
	static Trigger BranchSevenScoreTrigger = new Trigger(() -> dsHIDHandler.getBranch7Button());
	static Trigger BranchEightScoreTrigger = new Trigger(() -> dsHIDHandler.getBranch8Button());
	static Trigger BranchNineScoreTrigger = new Trigger(() -> dsHIDHandler.getBranch9Button());
	static Trigger BranchTenScoreTrigger = new Trigger(() -> dsHIDHandler.getBranch10Button());
	static Trigger BranchElevenScoreTrigger = new Trigger(() -> dsHIDHandler.getBranch11Button());
	static Trigger BranchTwelveScoreTrigger = new Trigger(() -> dsHIDHandler.getBranch12Button());
	static Trigger L2Trigger = new Trigger(() -> dsHIDHandler.getLevel1and2ButtonPressed());
	static Trigger L3Trigger = new Trigger(() -> dsHIDHandler.getLevel3ButtonPressed());
	static Trigger L4Trigger = new Trigger(() -> dsHIDHandler.getLevel4ButtonPressed());
	public static Trigger RunCoralTrigger = new Trigger(() -> dsHIDHandler.getRunButton());
	public static Trigger IntakeAlgaeTrigger = new Trigger(() -> dsHIDHandler.getIntakeAlgaeButton());
	public static Trigger ScoreAlgaeReef = new Trigger(() -> dsHIDHandler.getScoreProcessorButton());
	public static Trigger manualElevatorUp = new Trigger(() -> dsHIDHandler.getManualElevatorUp()); // ded
	public static Trigger manualElevatorDown = new Trigger(() -> dsHIDHandler.getManualElevatorDown()); // ded
	public static Trigger manualArmUp = new Trigger(() -> dsHIDHandler.getManualArmUp()); // ded
	public static Trigger manualArmDown = new Trigger(() -> dsHIDHandler.getManualArmDown()); // ded
	static Trigger holdReefAlgae = new Trigger(() -> dsHIDHandler.getActivateManualArmSwitch());
	static Trigger reefAlgaePressed = new Trigger(() -> dsHIDHandler.getReefAlgaeSwitchPressed());
	static Trigger rezeroButton = new Trigger(() -> dsHIDHandler.getGoToProcessorButton());
	static Trigger reefAlgaeReleased = new Trigger(() -> dsHIDHandler.getReefAlgaeSwitchReleased());
	static Trigger manualReefPressed = new Trigger(() -> dsHIDHandler.getUnusedRightSwitchPressed());
	static Trigger manualReefReleased = new Trigger(() -> dsHIDHandler.getUnusedRightSwitchPressed());
	static Trigger forceResetReef = new Trigger(() -> dsHIDHandler.getResetReef());
	static Trigger robotRed = new Trigger(() -> Robot.isRed);
	public static int currentTest = 0;
	@AutoLogOutput(key = "RobotState/currentPath")
	public static String currentPath = "";
	public static Field2d field = new Field2d();
	public static boolean userDrive = true;
	public static boolean withinLineTolerance = false;
	@AutoLogOutput(key = "RobotState/miloMad")
	public static boolean miloMad = false;
	// Simulation
	public static Rebuilt2026FieldSimulation fieldSimulation = null;
	public static Command currentAuto, lastAuto = null;
	public static Map<String, Pair<Pose2d, Pose2d>> autoPaths = new HashMap<>();
	public static String closestChoreoPath = ""; // auto updates from Pathfinder, DON'T TOUCH!
	public static boolean grabbingAlgae = false; // auto updates from Pathfinder, DON'T TOUCH!
	int currentUpdate = 0;
	public static Pose2d startingPoseCache = new Pose2d();
	// Adjustable PathFollowing
	public static LoggableTunedNumber pathFollowingMaxLinearSpeed = new LoggableTunedNumber(
			"PathFollowing/MaxLinearSpeed", 5.5,
			TuningConstants.isTuningMacros),
			pathFollowingMaxAngularSpeed = new LoggableTunedNumber("PathFollowing/MaxAngularSpeed",
					DriveConstants.pathConstraints.maxAngularVelocityRadPerSec(), TuningConstants.isTuningMacros),
			pathFollowingMaxAcceleration = new LoggableTunedNumber("PathFollowing/MaxAcceleration", 30,
					TuningConstants.isTuningMacros),
			pathFollowingMaxAngularAcceleration = new LoggableTunedNumber("PathFollowing/MaxAngularAcceleration",
					DriveConstants.pathConstraints.maxAngularAccelerationRadPerSecSq(), TuningConstants.isTuningMacros),
			pathFollowingToleranceBeforeCustom = new LoggableTunedNumber("PathFollowing/ToleranceBeforeCustom",
					1,
					TuningConstants.isTuningMacros),
			pathFollowingToleranceDuringExactLineUp = new LoggableTunedNumber(
					"PathFollowing/ToleranceDuringExactLineup", .045,
					TuningConstants.isTuningMacros),
			scoreMinimumSpeed = new LoggableTunedNumber("PathFollowing/ScoreMaximumSpeed", .1,
					TuningConstants.isTuningMacros),
			leaveMinimumSpeed = new LoggableTunedNumber("PathFollowing/LeaveMinimumSpeed", .5,
					TuningConstants.isTuningMacros);
	ModuleLimits normalSpeeds = DriveConstants.moduleLimitsLow;

	public static void precalculateAllStartAndEndChoreos() {
		File choreoDirectory = new File(Filesystem.getDeployDirectory(),
				"choreo/");
		for (String choreo : choreoDirectory.list()) {
			// count number of . in the name using regex
			int dotCount = choreo.split("\\.", -1).length - 1;
			if (choreo.contains(".traj") && dotCount == 1) {
				// remove the .traj from the name
				choreo = choreo.replace(".traj", "");
				try {
					// get only the first path, as all choreo files should only have one path
					PathPlannerPath path = PathPlannerPath.fromChoreoTrajectory(choreo);
					autoPaths.put(choreo, new Pair<>(path.getStartingHolonomicPose().get(), new Pose2d(
							path.getPoint(path.getAllPathPoints().size() - 1).position,
							path.getGoalEndState().rotation())));
					// put the flipped/mirrored path in the map as well
					autoPaths.put(choreo + "Flipped",
							new Pair<>(GeomUtil.apply(path.getStartingHolonomicPose().get(), true),
									GeomUtil.apply(new Pose2d(
											path.getPoint(path.getAllPathPoints().size() - 1).position,
											path.getGoalEndState().rotation().plus(new Rotation2d(Math.PI))), true)));
				} catch (Exception e) {
					e.printStackTrace();
				}

			}
		}
	}

	/**
	 * The container for the robot. Contains subsystems, OI devices, and
	 * commands. y * @throws NotActiveException IF mecanum and Replay
	 */
	private static GyroIO disabledNavX() {
		DriverStationErrors.reportWarning(
				"Studica navX support is disabled until a 2027-compatible vendordep is published.",
				false);
		return new GyroIO() {};
	}

	public RobotContainer() {
		/*
		 * These example states were originally used in 2025, retrofit to be an example
		 * (placeholder levels used)
		 * essentially each one of these choosers corresponds to a macro segment which
		 * then returns a series of commands
		 */
		// Joystick connection warning suppression is no longer a public 2027 API.
		// We check to see what drivetrain type we have here, and create the correct
		// drivetrain system based on that.
		// If we get something wacky, throw an error
		String raw = PosePlotterUtil.getAutoString();
		Pose2d startingPose = new Pose2d();

		if (raw != null) {
			var planOpt = PosePlotterUtil.tryGetPlan();
			if (planOpt.isPresent()) {
				TouchboardAutoPlan plan = planOpt.get();

				// startPose from JSON (fallback if missing)
				if (plan.startPose != null) {
					startingPose = new Pose2d(
							plan.startPose.x,
							GeomUtil.applyY(plan.startPose.y, true),
							new Rotation2d());
				} else {
					startingPose = new Pose2d(4.398, 7.586, new Rotation2d());
				}
			} else {
				startingPose = new Pose2d(4.398, 7.586, new Rotation2d());
			}
		} else {
			startingPose = new Pose2d(4.398, 7.586, new Rotation2d());
		}
		startingPose = GeomUtil.apply(startingPose, false);
		switch (Constants.currentMode) {
			case REAL:
				switch (DriveConstants.driveType) {
					case SWERVE:

						switch (DriveConstants.robotMotorController) {
							case CTRE_ON_RIO:
							case CTRE_ON_SYSTEMCORE:
								switch (DriveConstants.gyroType) {
									case NAVX:
										switch (DriveConstants.swerveModuleType) {
											case SHIFTING_THIFTYSWERVE:
												// ignore encoder type, assume cancoder
												drivetrainS = new Swerve(disabledNavX(),
														new ModuleIOKrakenFOCShifting(0),
														new ModuleIOKrakenFOCShifting(1),
														new ModuleIOKrakenFOCShifting(2),
														new ModuleIOKrakenFOCShifting(3));
												break;
											case THRIFTYSWERVE:
											case SDSMK4I:
												if (DriveConstants.useThriftyEncoder) {
													drivetrainS = new Swerve(disabledNavX(),
															new ModuleIOKrakenFOCWithThrifty(0),
															new ModuleIOKrakenFOCWithThrifty(1),
															new ModuleIOKrakenFOCWithThrifty(2),
															new ModuleIOKrakenFOCWithThrifty(3));
												} else {
													drivetrainS = new Swerve(disabledNavX(),
															new ModuleIOKrakenFOC(0),
															new ModuleIOKrakenFOC(1),
															new ModuleIOKrakenFOC(2),
															new ModuleIOKrakenFOC(3));
												}
												break;
										}
										break;
									case PIGEON:
										switch (DriveConstants.swerveModuleType) {
											case SHIFTING_THIFTYSWERVE:
												drivetrainS = new Swerve(new GyroIOPigeon2(),
														new ModuleIOKrakenFOCShifting(0),
														new ModuleIOKrakenFOCShifting(1),
														new ModuleIOKrakenFOCShifting(2),
														new ModuleIOKrakenFOCShifting(3));
												break;
											case THRIFTYSWERVE:
											case SDSMK4I:
												drivetrainS = new Swerve(new GyroIOPigeon2(),
														new ModuleIOKrakenFOC(0),
														new ModuleIOKrakenFOC(1),
														new ModuleIOKrakenFOC(2),
														new ModuleIOKrakenFOC(3));
												break;
										}
										break;
									default:
										break;
								}
								break;
							case NEO_SPARK_MAX:
							case VORTEX_SPARK_FLEX:
								switch (DriveConstants.gyroType) {
									case NAVX:
										drivetrainS = new Swerve(disabledNavX(),
												new ModuleIOSparkBase(0), new ModuleIOSparkBase(1),
												new ModuleIOSparkBase(2), new ModuleIOSparkBase(3));
										break;
									case PIGEON:
										drivetrainS = new Swerve(new GyroIOPigeon2(),
												new ModuleIOSparkBase(0), new ModuleIOSparkBase(1),
												new ModuleIOSparkBase(2), new ModuleIOSparkBase(3));
									default:
										break;
								}
								break;
						}
						break;
					case TANK:
						switch (DriveConstants.robotMotorController) {
							case CTRE_ON_RIO:
							case CTRE_ON_SYSTEMCORE:

								switch (DriveConstants.gyroType) {
									case PIGEON:
										drivetrainS = new Tank(
												new TankIOTalonFX(new GyroIOPigeon2()));
										break;
									case NAVX:
										drivetrainS = new Tank(new TankIOTalonFX(disabledNavX()));
										break;
								}
								break;
							case NEO_SPARK_MAX:
							case VORTEX_SPARK_FLEX:

								switch (DriveConstants.gyroType) {
									case PIGEON:
										drivetrainS = new Tank(
												new TankIOSparkBase(new GyroIOPigeon2()));
										break;
									case NAVX:
										drivetrainS = new Tank(new TankIOSparkBase(disabledNavX()));
										break;
								}
								break;
						}
						break;
					case MECANUM:
						switch (DriveConstants.robotMotorController) {

							case CTRE_ON_RIO:
							case CTRE_ON_SYSTEMCORE:
								switch (DriveConstants.gyroType) {
									case PIGEON:
										drivetrainS = new Mecanum(
												new MecanumIOTalonFX(new GyroIOPigeon2()));
										break;
									case NAVX:
										drivetrainS = new Mecanum(
												new MecanumIOTalonFX(disabledNavX()));
										break;
								}
								break;

							case NEO_SPARK_MAX:
							case VORTEX_SPARK_FLEX:
								switch (DriveConstants.gyroType) {
									case PIGEON:
										drivetrainS = new Mecanum(
												new MecanumIOSparkBase(new GyroIOPigeon2()));
										break;
									case NAVX:
										drivetrainS = new Mecanum(
												new MecanumIOSparkBase(disabledNavX()));
										break;
								}
								break;
						}
						break;
					// Placeholder values
					default:
						throw new IllegalArgumentException(
								"Unknown drivetrain implementation type, please check DriveConstants.java!");
				}
				FlywheelIO flywheelIO = null;
				switch (StateSpaceConstants.Flywheel.motorVendor) {
					case CTRE_ON_RIO:
					case CTRE_ON_SYSTEMCORE:
						flywheelIO = new FlywheelIOTalon();
						break;
					case NEO_SPARK_MAX:
					case VORTEX_SPARK_FLEX:
						flywheelIO = new FlywheelIOSpark();
						break;
					default:
						throw new IllegalArgumentException("Unknown implementation type, please check StateSpaceConstants.java!");
				}
				FlywheelEncoderIO flywheelEncoder = null;
				switch (StateSpaceConstants.Flywheel.encoderType) {
					case CTRE:
						flywheelEncoder = new FlywheelEncoderIOCANCoder(StateSpaceConstants.Flywheel.kEncoderID,
								StateSpaceConstants.Flywheel.CANBus, "FlywheelEncoder",
								StateSpaceConstants.Flywheel.encoderGearing,
								StateSpaceConstants.Flywheel.encoderOffsetRotations,
								StateSpaceConstants.Flywheel.isEncoderInverted);
						break;
					case REV_ABSOLUTE:
						if (flywheelIO instanceof FlywheelIOSpark) {
							flywheelEncoder = new FlywheelEncoderIOREVAbsolute(
									(SparkBase) flywheelIO.getSelfCheckingHardware().get(0).getHardware(),
									StateSpaceConstants.Flywheel.encoderGearing,
									StateSpaceConstants.Flywheel.encoderOffsetRotations,
									StateSpaceConstants.Flywheel.isEncoderInverted);
						} else {
							throw new IllegalArgumentException("REV Absolute Encoders require a SPARK to run them!");
						}
						break;
					case THRIFTY_ABSOLUTE:
						flywheelEncoder = new FlywheelEncoderIOThriftyAbsolute(
								StateSpaceConstants.Flywheel.kEncoderID,
								StateSpaceConstants.Flywheel.encoderGearing,
								StateSpaceConstants.Flywheel.encoderOffsetRotations,
								StateSpaceConstants.Flywheel.isEncoderInverted);
						break;
					case DUTY_CYCLE:
						flywheelEncoder = new FlywheelEncoderIODutyCycle(
								StateSpaceConstants.Flywheel.kEncoderID,
								StateSpaceConstants.Flywheel.encoderGearing,
								StateSpaceConstants.Flywheel.encoderOffsetRotations,
								StateSpaceConstants.Flywheel.isEncoderInverted);
						break;
					case NO_ATTACHED_ENCODER:
						flywheelEncoder = null;
						break;
					default:
						throw new IllegalArgumentException(
								"Unknown implementation type, please check StateSpaceConstants.java!");
				}
				flywheelS = new FlywheelS(flywheelIO, flywheelEncoder);
				flywheelIO = null;
				flywheelEncoder = null;

				SingleJointedArmIO armIO = null;
				switch (StateSpaceConstants.SingleJointedArm.motorVendor) {
					case CTRE_ON_RIO:
					case CTRE_ON_SYSTEMCORE:
						armIO = new SingleJointedArmIOTalon();
						break;
					case NEO_SPARK_MAX:
					case VORTEX_SPARK_FLEX:
						armIO = new SingleJointedArmIOSpark();
						break;
					default:
						throw new IllegalArgumentException("Unknown implementation type, please check StateSpaceConstants.java!");

				}
				SingleJointedArmEncoderIO singleJointedArmEncoder = null;
				switch (StateSpaceConstants.SingleJointedArm.encoderType) {
					case CTRE:
						singleJointedArmEncoder = new SingleJointedArmEncoderIOCANCoder(StateSpaceConstants.SingleJointedArm.kEncoderID,
								StateSpaceConstants.SingleJointedArm.CANBus,
								"SingleJointedArmEncoder", StateSpaceConstants.SingleJointedArm.encoderGearing,
								StateSpaceConstants.SingleJointedArm.encoderOffsetRotations,
								StateSpaceConstants.SingleJointedArm.isEncoderInverted);
						break;
					case REV_ABSOLUTE:
						if (armIO instanceof SingleJointedArmIOSpark) {
							singleJointedArmEncoder = new SingleJointedArmEncoderIOREVAbsolute(
									(SparkBase) armIO.getSelfCheckingHardware().get(0).getHardware(),
									StateSpaceConstants.SingleJointedArm.encoderGearing,
									StateSpaceConstants.SingleJointedArm.encoderOffsetRotations,
									StateSpaceConstants.SingleJointedArm.isEncoderInverted);
						} else {
							throw new IllegalArgumentException("REV Absolute Encoders require a SPARK to run them!");
						}
						break;
					case THRIFTY_ABSOLUTE:
						singleJointedArmEncoder = new SingleJointedArmEncoderIOThriftyAbsolute(
								StateSpaceConstants.SingleJointedArm.kEncoderID,
								StateSpaceConstants.SingleJointedArm.encoderGearing,
								StateSpaceConstants.SingleJointedArm.encoderOffsetRotations,
								StateSpaceConstants.SingleJointedArm.isEncoderInverted);
						break;
					case DUTY_CYCLE:
						singleJointedArmEncoder = new SingleJointedArmEncoderIODutyCycle(
								StateSpaceConstants.SingleJointedArm.kEncoderID,
								StateSpaceConstants.SingleJointedArm.encoderGearing,
								StateSpaceConstants.SingleJointedArm.encoderOffsetRotations,
								StateSpaceConstants.SingleJointedArm.isEncoderInverted);
						break;
					case NO_ATTACHED_ENCODER:
						singleJointedArmEncoder = null;
						break;
					default:
						throw new IllegalArgumentException(
								"Unknown implementation type, please check StateSpaceConstants.java!");
				}
				armS = new SingleJointedArmS(armIO, singleJointedArmEncoder);
				armIO = null;
				singleJointedArmEncoder = null;

				ElevatorIO elevatorIO = null;
				switch (StateSpaceConstants.Elevator.motorVendor) {
					case CTRE_ON_RIO:
					case CTRE_ON_SYSTEMCORE:

						elevatorIO = new ElevatorIOTalon();
						break;
					case NEO_SPARK_MAX:
					case VORTEX_SPARK_FLEX:
						elevatorIO = new ElevatorIOSpark();
						break;
					default:
						throw new IllegalArgumentException("Unknown implementation type, please check StateSpaceConstants.java!");
				}
				ElevatorEncoderIO elevatorEncoder = null;
				switch (StateSpaceConstants.Elevator.encoderType) {
					case CTRE:
						elevatorEncoder =
								new ElevatorEncoderIOCANCoder(StateSpaceConstants.Elevator.kEncoderID,
										StateSpaceConstants.SingleJointedArm.CANBus, "elevatorEncoder",StateSpaceConstants.Elevator.encoderGearing,
										StateSpaceConstants.Elevator.encoderOffsetRotations,
										StateSpaceConstants.SingleJointedArm.isEncoderInverted);
						break;
					case REV_ABSOLUTE:
						if (elevatorIO instanceof ElevatorIOSpark) {
							elevatorEncoder = new ElevatorEncoderIOREVAbsolute(
									(SparkBase) elevatorIO.getSelfCheckingHardware().get(0).getHardware(),
									StateSpaceConstants.Elevator.encoderGearing,
									StateSpaceConstants.Elevator.encoderOffsetRotations,
									StateSpaceConstants.Elevator.isEncoderInverted);
						} else {
							throw new IllegalArgumentException("REV Absolute Encoders require a SPARK to run them!");
						}
						break;
					case THRIFTY_ABSOLUTE:
						elevatorEncoder = new ElevatorEncoderIOThriftyAbsolute(
								StateSpaceConstants.Elevator.kEncoderID,
								StateSpaceConstants.Elevator.encoderGearing,
								StateSpaceConstants.Elevator.encoderOffsetRotations,
								StateSpaceConstants.Elevator.isEncoderInverted);
						break;
					case DUTY_CYCLE:
						elevatorEncoder = new ElevatorEncoderIODutyCycle(
								StateSpaceConstants.Elevator.kEncoderID,
								StateSpaceConstants.Elevator.encoderGearing,
								StateSpaceConstants.Elevator.encoderOffsetRotations,
								StateSpaceConstants.Elevator.isEncoderInverted);
						break;
					case NO_ATTACHED_ENCODER:
						elevatorEncoder = null;
						break;
					default:
						throw new IllegalArgumentException(
								"Unknown implementation type, please check StateSpaceConstants.java!");
				}
				elevatorS = new ElevatorS(elevatorIO, elevatorEncoder);
// DEPRECATED: 				switch (StateSpaceConstants.DoubleJointedArm.doubleJointedEncoderType) {
// DEPRECATED: 					case CTRE:
// DEPRECATED: 						doubleJointedArmS = new DoubleJointedArmS(new DoubleJointedArmIOTalon(),
// DEPRECATED: 								new DoubleJointedArmArmEncoderIOCANCoder(StateSpaceConstants.DoubleJointedArm.kArmEncoderID,
// DEPRECATED: 										StateSpaceConstants.DoubleJointedArm.CANBus, "doubleJointedArmArmEncoder",
// DEPRECATED: 										StateSpaceConstants.DoubleJointedArm.armEncoderGearing,
// DEPRECATED: 										Units.rotationsToRadians(StateSpaceConstants.DoubleJointedArm.armEncoderOffsetRotations),
// DEPRECATED: 										StateSpaceConstants.DoubleJointedArm.isArmEncoderInverted),
// DEPRECATED: 								new DoubleJointedArmElbowEncoderIOCANCoder(StateSpaceConstants.DoubleJointedArm.kElbowEncoderID,
// DEPRECATED: 										StateSpaceConstants.DoubleJointedArm.CANBus, "doubleJointedArmElbowEncoder",
// DEPRECATED: 										StateSpaceConstants.DoubleJointedArm.elbowEncoderGearing,
// DEPRECATED: 										Units.rotationsToRadians(StateSpaceConstants.DoubleJointedArm.elbowEncoderOffsetRotations),
// DEPRECATED: 										StateSpaceConstants.DoubleJointedArm.isElbowEncoderInverted));
// DEPRECATED: 						break;
// DEPRECATED: 					case NO_ATTACHED_ENCODER:
// DEPRECATED: 						doubleJointedArmS = new DoubleJointedArmS(new DoubleJointedArmIOTalon(), null, null);
// DEPRECATED: 						break;
// DEPRECATED: 					case DUTY_CYCLE:
// DEPRECATED: 						doubleJointedArmS = new DoubleJointedArmS(new DoubleJointedArmIOTalon(),
// DEPRECATED: 								new DoubleJointedArmArmEncoderIODutyCycle(StateSpaceConstants.DoubleJointedArm.kArmEncoderID,
// DEPRECATED: 										StateSpaceConstants.DoubleJointedArm.armEncoderGearing,
// DEPRECATED: 										Units.rotationsToRadians(StateSpaceConstants.DoubleJointedArm.armEncoderOffsetRotations),
// DEPRECATED: 										StateSpaceConstants.DoubleJointedArm.isArmEncoderInverted),
// DEPRECATED: 								new DoubleJointedArmElbowEncoderIODutyCycle(StateSpaceConstants.DoubleJointedArm.kElbowEncoderID,
// DEPRECATED: 										StateSpaceConstants.DoubleJointedArm.elbowEncoderGearing,
// DEPRECATED: 										Units.rotationsToRadians(StateSpaceConstants.DoubleJointedArm.elbowEncoderOffsetRotations),
// DEPRECATED: 										StateSpaceConstants.DoubleJointedArm.isElbowEncoderInverted));
// DEPRECATED: 						break;
// DEPRECATED: 					case THRIFTY_ABSOLUTE:
// DEPRECATED: 						doubleJointedArmS = new DoubleJointedArmS(new DoubleJointedArmIOTalon(),
// DEPRECATED: 								new DoubleJointedArmArmEncoderIOThriftyAbsolute(StateSpaceConstants.DoubleJointedArm.kArmEncoderID,
// DEPRECATED: 										StateSpaceConstants.DoubleJointedArm.armEncoderGearing,
// DEPRECATED: 										Units.rotationsToRadians(StateSpaceConstants.DoubleJointedArm.armEncoderOffsetRotations),
// DEPRECATED: 										StateSpaceConstants.DoubleJointedArm.isArmEncoderInverted),
// DEPRECATED: 								new DoubleJointedArmElbowEncoderIOThriftyAbsolute(StateSpaceConstants.DoubleJointedArm.kElbowEncoderID,
// DEPRECATED: 										StateSpaceConstants.DoubleJointedArm.elbowEncoderGearing,
// DEPRECATED: 										Units.rotationsToRadians(StateSpaceConstants.DoubleJointedArm.elbowEncoderOffsetRotations),
// DEPRECATED: 										StateSpaceConstants.DoubleJointedArm.isElbowEncoderInverted));
// DEPRECATED: 						break;
// DEPRECATED: 					default:
// DEPRECATED: 						throw new IllegalArgumentException(
// DEPRECATED: 								"Due to REVLib 2025's changes to absolute encoders, sparkAnalog and REVAbsoluteEncoder are not supported for double jointed arms");

// DEPRECATED: 				}
		System.out.println("REAL SETUP DONE!");
				break;
			case SIM:
				GyroSimulation gyroSimulation = null;
				switch (DriveConstants.gyroType) {
					case PIGEON:
						gyroSimulation = GyroSimulation.createPigeon2();
						break;
					case NAVX:
						gyroSimulation = GyroSimulation.createNav2X();
						break;
				}
				switch (DriveConstants.driveType) {
					case SWERVE:
						SwerveModuleSimulation[] moduleSimulations = new SwerveModuleSimulation[4];
						ModuleIO[] moduleIOSims = new ModuleIO[4];
						for (int i = 0; i < 4; i++) {
							switch (DriveConstants.swerveModuleType) {
								case SDSMK4I:
									moduleSimulations[i] = SwerveModuleSimulation
											.getMark4i(DriveConstants.getDriveTrainMotors(1),
													DriveConstants.getDriveTrainMotors(1),
													DriveConstants.gripType.cof, 2)
											.get();
									break;
								case THRIFTYSWERVE:
								case SHIFTING_THIFTYSWERVE:
									moduleSimulations[i] = SwerveModuleSimulation
											.getThriftySwerve(DriveConstants.getDriveTrainMotors(1),
													DriveConstants.getDriveTrainMotors(1),
													DriveConstants.gripType.cof, 2)
											.get();
									break;
								default:
									throw new IllegalArgumentException(
											"Unknown implementation type for module, please check DriveConstants.java!");
							}
							moduleIOSims[i] = new ModuleIOSim(moduleSimulations[i]);
						}

						drivetrainS = new Swerve(new GyroIOSim(gyroSimulation), moduleIOSims[0],
								moduleIOSims[1], moduleIOSims[2], moduleIOSims[3]);
						SwerveDriveSimulation driveSim = new SwerveDriveSimulation(
								DriveConstants.mainRobotProfile.robotMass,
								DriveConstants.kBumperToBumperWidth, DriveConstants.kBumperToBumperLength,
								new SwerveModuleSimulation[] { moduleSimulations[0], moduleSimulations[1],
										moduleSimulations[2], moduleSimulations[3]
								}, DriveConstants.kModuleTranslations, gyroSimulation,
								GeomUtil.apply(startingPose, false), drivetrainS::resetPose);
						fieldSimulation = new Rebuilt2026FieldSimulation(driveSim);
						fieldSimulation.placeGamePiecesOnField(true);
						AIRobotInSimulation.startOpponentRobotSimulations(); // Start your engines...
						break;
					case TANK:
						final DifferentialDriveKinematics diffKinematics = new DifferentialDriveKinematics(
								DriveConstants.kChassisWidth);
						final GyroIOSim tankGyroIOSim = new GyroIOSim(gyroSimulation);
						TankIOSim tankIOSim = new TankIOSim(tankGyroIOSim);
						drivetrainS = new Tank(tankIOSim);
						TankDriveSimulation tankSim = new TankDriveSimulation(DriveConstants.mainRobotProfile,
								gyroSimulation,
								diffKinematics,
								GeomUtil.apply(startingPose, false),
								(Tank) drivetrainS,
								tankIOSim,
								drivetrainS::resetPose);
						fieldSimulation = new Rebuilt2026FieldSimulation(tankSim);
						fieldSimulation.placeGamePiecesOnField(true);
						AIRobotInSimulation.startOpponentRobotSimulations(); // Start your engines...

						break;
					default:
						final MecanumDriveKinematics mechKinematics = new MecanumDriveKinematics(
								DriveConstants.kModuleTranslations[0],
								DriveConstants.kModuleTranslations[1],
								DriveConstants.kModuleTranslations[2],
								DriveConstants.kModuleTranslations[3]);
						final GyroIOSim mecanumGyroIOSim = new GyroIOSim(gyroSimulation);
						MecanumIOSim mecanumIOSim = new MecanumIOSim(mecanumGyroIOSim);
						drivetrainS = new Mecanum(mecanumIOSim);
						MecanumDriveSimulation mecanumSim = new MecanumDriveSimulation(DriveConstants.mainRobotProfile,
								gyroSimulation,
								mechKinematics,
								GeomUtil.apply(startingPose, false),
								(Mecanum) drivetrainS,
								mecanumIOSim,
								drivetrainS::resetPose);
						fieldSimulation = new Rebuilt2026FieldSimulation(mecanumSim);
						fieldSimulation.placeGamePiecesOnField(true);
						AIRobotInSimulation.startOpponentRobotSimulations(); // Start your engines...
						break;
				}

				flywheelS = new FlywheelS(new FlywheelIOSim(), new FlywheelEncoderIO(){});
			armS = new SingleJointedArmS(new SingleJointedArmIOSim(), new SingleJointedArmEncoderIO(){});
			elevatorS = new ElevatorS(new ElevatorIOSim(), new ElevatorEncoderIO(){});
// DEPRECATED: 			doubleJointedArmS = new DoubleJointedArmS(new DoubleJointedArmIOSim(),new DoubleJointedArmArmEncoderIO(){}, new DoubleJointedArmElbowEncoderIO(){});
		System.out.println("SIM SETUP DONE!");
				break;
			default:
				switch (DriveConstants.driveType) {
					case SWERVE:
						drivetrainS = new Swerve(new GyroIO() {
						}, new ModuleIO() {
						},
								new ModuleIO() {
								}, new ModuleIO() {
								}, new ModuleIO() {
								});
						break;
					case TANK:
						drivetrainS = new Tank(new TankIO() {
						});
						break;
					case MECANUM:
						drivetrainS = new Mecanum(new MecanumIO() {
						});
				}
				flywheelS = new FlywheelS(new FlywheelIO(){}, new FlywheelEncoderIO(){});
							armS = new SingleJointedArmS(new SingleJointedArmIO(){}, new SingleJointedArmEncoderIO(){});
							elevatorS = new ElevatorS(new ElevatorIO(){}, new ElevatorEncoderIO(){});
// DEPRECATED: 							doubleJointedArmS = new DoubleJointedArmS(new DoubleJointedArmIO(){}, new DoubleJointedArmArmEncoderIO(){}, new DoubleJointedArmElbowEncoderIO(){});
		}

		drivetrainS.resetPose(GeomUtil.apply(startingPose, false));
		flywheelS.setDefaultCommand(new FlywheelC(flywheelS));
		armS.setDefaultCommand(new SingleJointedArmC(armS));
		elevatorS.setDefaultCommand(new ElevatorC(elevatorS));
// DEPRECATED: 		doubleJointedArmS.setDefaultCommand(new DoubleJointedArmC(doubleJointedArmS));
		drivetrainS.setDefaultCommand(new DrivetrainC(drivetrainS));
		Pathfinding.setPathfinder(pathFinder);
		// algaeScorer.setDefaultCommand(new AlgaeScorerC(algaeScorer));
		// superStructureNotifier = new Notifier(superStructure::periodic);
		// superStructureNotifier.startPeriodic(.01);
		// Add all the auto commands to the auto builder

		// Make sure to watch your flipped poses. Our custom DriveToPose and all of
		// those do NOT auto flip for red.
		// PathPlanner 2027 SystemCore alpha-3 only accepts Choreo trajectory format
		// version 1. Keep the 2026 v2/v3 trajectories in deploy for later conversion,
		// but do not load them until a compatible Choreo/PathPlanner release exists.
		// precalculateAllStartAndEndChoreos();

		if (Constants.isCompetition) {
			PPLibTelemetry.enableCompetitionMode();
		}

		motionWarmup = com.pathplanner.lib.commands.FollowPathCommand.warmupCommand()
                .andThen(new PathfindingCommand(
				new Pose2d(15.0, 4.0, Rotation2d.k180deg),
				new PathConstraints(8, 11, 4, 4),
				() -> new Pose2d(1.5, 4, Rotation2d.ZERO),
				ChassisVelocities::new,
				(speeds, feedforwards) -> {
				},
				new PPHolonomicDriveController(
						new PIDConstants(5.0, 0.0, 0.0), new PIDConstants(5.0, 0.0, 0.0)),
				DriveConstants.mainConfig))
				.andThen(Commands.print("[PathPlanner] PathfindingCommand finished warmup"))
				.ignoringDisable(true)
				.finallyDo(() -> RobotContainer.field.getObject("target pose")
						.setPose(new Pose2d(-50, -50, new Rotation2d())));
        if (!org.wpilib.driverstation.RobotState.isEnabled()) CommandScheduler.getInstance().schedule(motionWarmup);
		/*
		 * if (!superStructure.leds.gifFound(ImageStates.Error)) {
		 * Logger.recordOutput("LEDS/Main",
		 * "No images found for " + ImageStates.Error.name());
		 * }
		 */

		if (!AutoBuilder.isConfigured()) {
			throw new RuntimeException(
					"AutoBuilder was not configured before attempting to build an auto chooser");
		}
		// Avoid scanning legacy .auto files that reference unsupported 2026 Choreo
		// trajectories. Feature branches can add compatible autos to this chooser.
		autoChooser = new LoggedNetworkChooser<>("Auto Routine");
		addAutoOption(true, "DynamicPathing",
				Commands.defer(() -> PosePlotterUtil.getAuto(), Set.of(drivetrainS)));
		if (drivetrainS instanceof Swerve) {
			Command orientBeforeData = ((Swerve) drivetrainS).orientModules(Swerve.getCircleOrientations());
			addAutoOption(false, "Wheel Radius Characterization",
					orientBeforeData
							.andThen(new WheelRadiusCharacterization(drivetrainS,
									WheelRadiusCharacterization.Direction.CLOCKWISE))
							.withName("DRIVE wheel radius characterization"));
		} else {
			addAutoOption(false, "Wheel Radius Characterization",
					new WheelRadiusCharacterization(drivetrainS,
							WheelRadiusCharacterization.Direction.CLOCKWISE)
							.withName("DRIVE wheel radius characterization"));
		}
		addAutoOption(false, "Drive Static Characterization",
				new StaticCharacterization(drivetrainS, drivetrainS::runCharacterization,
						drivetrainS::getCharacterizationVelocity)
						.finallyDo(drivetrainS::endCharacterization)
						.withName("Drive Static Characterization"));
		addAutoOption(false, "Drive FeedForward Characterization",
				new FeedForwardCharacterization(drivetrainS, drivetrainS::runCharacterization,
						drivetrainS::getCharacterizationVelocity, () -> false) // NEVER automatically end. MUST disable
																				// to end.
						.finallyDo(drivetrainS::endCharacterization)
						.withName("Drive FeedForward Characterization"));
		addAutoOption(false, "Flywheel Static Characterization",
				new StaticCharacterization(flywheelS, flywheelS::runVolts, flywheelS::getCharacterizationVelocity)
						.finallyDo(flywheelS::endCharacterization)
						.withName("Flywheel Static Characterization"));
		addAutoOption(false, "Flywheel Characterization",
				new FeedForwardCharacterization(flywheelS, flywheelS::runVolts,
						flywheelS::getCharacterizationVelocity, () -> false)
						.finallyDo(flywheelS::endCharacterization)
						.withName("Flywheel Characterization"));
		addAutoOption(false, "Single Jointed Arm Static Characterization",
				new StaticCharacterization(armS, armS::runVolts, armS::getCharacterizationVelocity)
						.finallyDo(armS::endCharacterization)
						.withName("Single Jointed Arm Static Characterization"));
		addAutoOption(false, "Single Jointed Arm Characterization",
				new FeedForwardCharacterization(armS, armS::runVolts,
						armS::getCharacterizationVelocity, armS::isCharacterizationInLimit)
						.finallyDo(armS::endCharacterization)
						.withName("Single Jointed Arm Characterization"));
		addAutoOption(false, "Elevator Static Characterization",
				new StaticCharacterization(elevatorS, elevatorS::runVolts, elevatorS::getCharacterizationVelocity)
						.finallyDo(elevatorS::endCharacterization)
						.withName("Elevator Static Characterization"));
		addAutoOption(false, "Elevator Characterization",
				new FeedForwardCharacterization(elevatorS, elevatorS::runVolts,
						elevatorS::getCharacterizationVelocity, elevatorS::isCharacterizationInLimit)
						.finallyDo(elevatorS::endCharacterization)
						.withName("Elevator Characterization"));
// DEPRECATED: 		autoChooser.addOption("Double Jointed Arm ARM Static Characterization",
// DEPRECATED: 				new StaticCharacterization(doubleJointedArmS, doubleJointedArmS::runArmVolts,
// DEPRECATED: 						doubleJointedArmS::getArmRadsPerSec)
// DEPRECATED: 						.finallyDo(doubleJointedArmS::endCharacterization)
// DEPRECATED: 						.withName("Double Jointed Arm ARM Static Characterization"));
// DEPRECATED: 		autoChooser.addOption("Double Jointed Arm ARM Characterization",
// DEPRECATED: 				new FeedForwardCharacterization(doubleJointedArmS, doubleJointedArmS::runArmVolts,
// DEPRECATED: 						doubleJointedArmS::getArmRadsPerSec, doubleJointedArmS::isArmCharacterizationAtLimit)
// DEPRECATED: 						.finallyDo(doubleJointedArmS::endCharacterization)
// DEPRECATED: 						.withName("Double Jointed Arm ARM Characterization"));
// DEPRECATED: 		autoChooser.addOption("Double Jointed Arm ELBOW Static Characterization",
// DEPRECATED: 				new StaticCharacterization(doubleJointedArmS, doubleJointedArmS::runElbowVolts,
// DEPRECATED: 						doubleJointedArmS::getElbowRadsPerSec)
// DEPRECATED: 						.finallyDo(doubleJointedArmS::endCharacterization)
// DEPRECATED: 						.withName("Double Jointed Arm ELBOW Static Characterization"));
// DEPRECATED: 		autoChooser.addOption("Double Jointed Arm ELBOW Characterization",
// DEPRECATED: 				new FeedForwardCharacterization(doubleJointedArmS, doubleJointedArmS::runElbowVolts,
// DEPRECATED: 						doubleJointedArmS::getElbowRadsPerSec, doubleJointedArmS::isElbowCharacterizationAtLimit)
// DEPRECATED: 						.finallyDo(doubleJointedArmS::endCharacterization)
// DEPRECATED: 						.withName("Double Jointed Arm ELBOW Characterization"));
		org.wpilib.tunable.Tunables.publish("SmartDashboard/Field", field);
		// Store the last known value of autoChooser.get()

		new Thread(() -> {
			while (true) {
				try {
					// Get the current value from autoChooser
					Command currentAutoValue = autoChooser.get();

					// Check if the value has changed
					if (currentAutoValue != null) {
						if (!currentAutoValue.equals(lastAuto)) {
							// Update the last known value
							lastAuto = currentAutoValue;
							// Run your logic
							try {
								currentAuto = currentAutoValue;
								List<Pose2d> poses = List.of();
                                if (currentAutoValue instanceof com.pathplanner.lib.commands.PathPlannerAuto) {
                                    var paths = com.pathplanner.lib.commands.PathPlannerAuto
                                            .getPathGroupFromAutoFile(currentAutoValue.getName());
                                    poses = paths.stream().flatMap(path -> path.getPathPoses().stream()).toList();
                                    if (!paths.isEmpty()) preview = new Preview(currentAutoValue, paths.get(0));
                                }
                                Logger.recordOutput("RobotState/autoPath", poses.toArray(Pose2d[]::new));
                                field.getObject("path").setPoses(poses);
                            } catch (Exception e) {
								System.err.println("NO FOUND PATH FOR DESIRED AUTO!! Dyanmic?");
								field.getObject("path").setPoses(
										new Pose2d[] { new Pose2d(-50, -50, new Rotation2d()),
												new Pose2d(-50.2, -50, new Rotation2d())
										});
							}
						}
					}

					// Sleep for a short duration to prevent excessive CPU usage
					Thread.sleep(250); // Adjust the interval as necessary
				} catch (InterruptedException e) {
					Thread.currentThread().interrupt();
					System.err.println("Polling thread interrupted");
					break;
				}
			}
		}).start();

		// Configure the trigger bindings
		configureBindings();
		addNTCommands();
	}

	public Optional<Rotation2d> getRotationTargetOverride() {
		// Some condition that should decide if we want to override rotation
		return angleOverrider;
	}
	private void configureBindings() {
		xButtonDrive
				.and(aButtonTest.or(bButtonTest).or(xButtonTest).or(yButtonTest)
						.negate())
				.onTrue(new InstantCommand(() -> {
					System.out.println("Zeroing Gyro");
					drivetrainS.zeroHeading();
					// drivetrainS.resetPose(GeomUtil.apply(startingPose.get(), false));
				}));

		startButtonDrive
				.onTrue(new InstantCommand(() -> DriveConstants.autoAvoidance = !DriveConstants.autoAvoidance));
		// aButtonDrive.whileTrue(superStructure.setGoalCommand(Goal.ONE_METER));
		aButtonDrive.whileTrue(
				Commands.defer(() -> PathFinder.goToPose(GeomUtil.apply(new Pose2d(8,3.5,Rotation2d.fromDegrees(-45)),false),() -> DriveConstants.pathConstraints, drivetrainS, false, 2, .5, .05),
						Set.of(drivetrainS))); //3.5,4
		bButtonDrive.whileTrue(PathFinder.goToAutoPilotPose(pathFinder,
				new frc.robot.utils.autopilot.APTarget(GeomUtil.apply(new Pose2d(8, 3.5, Rotation2d.fromDegrees(-45)), false)),
				drivetrainS, () -> DriveConstants.pathConstraints, 1, .02));
		/*
		 * yButtonDrive.whileTrue(superStructure.updateMacroAlgaeGrab(()
		 * ->false).andThen(Commands.defer(superStructure.scoreAt(xboxPosition, true,
		 * new PathConstraints(pathFollowingMaxLinearSpeed.get(),
		 * pathFollowingMaxAcceleration.get(), pathFollowingMaxAngularSpeed.get(),
		 * pathFollowingMaxAngularAcceleration.get()),
		 * pathFollowingToleranceBeforeCustom.get(),
		 * pathFollowingToleranceDuringExactLineUp.get(),scoreMinimumSpeed.get()),
		 * Set.of(drivetrainS) )));
		 */
		// These are examples of the go to line command

		/*leftBumperDrive.whileTrue(PathFinder.goToLine(drivetrainS,
				() -> Robot.isRed ? FieldConstants.CoralStation.redLeftTopFace.getTranslation()
						: FieldConstants.CoralStation.blueLeftTopFace.getTranslation(),
				() -> Robot.isRed ? FieldConstants.CoralStation.redLeftBottomFace.getTranslation()
						: FieldConstants.CoralStation.blueLeftBottomFace.getTranslation(),
				1.5,
				.125,
				999,
				() -> Robot.isRed ? FieldConstants.CoralStation.redLeftCenterFace.getRotation()
						: FieldConstants.CoralStation.blueLeftCenterFace.getRotation(),
				() -> DriveConstants.pathConstraints, () -> Robot.isRed ? "redLeft" : "blueLeft"));

		rightBumperDrive.whileTrue(PathFinder.goToLine(drivetrainS,
				() -> Robot.isRed ? FieldConstants.CoralStation.redRightTopFace.getTranslation()
						: FieldConstants.CoralStation.blueRightTopFace.getTranslation(),
				() -> Robot.isRed ? FieldConstants.CoralStation.redRightBottomFace.getTranslation()
						: FieldConstants.CoralStation.blueRightBottomFace.getTranslation(),
				1.5,
				.125,
				999,
				() -> Robot.isRed ? FieldConstants.CoralStation.redRightCenterFace.getRotation()
						: FieldConstants.CoralStation.blueRightCenterFace.getRotation(),
				() -> DriveConstants.pathConstraints, () -> Robot.isRed ? "redRight" : "blueRight"));*/
		driverPOVRight.onTrue(
				Commands.either(
						Commands.runOnce(() -> {
							((Swerve) drivetrainS).setCurrentModuleLimits(
									new ModuleLimits(normalSpeeds.maxDriveVelocity(), 99,
											normalSpeeds.maxSteeringVelocity()));
							((Swerve) drivetrainS).setCurrentLimit(
									999);
							miloMad = true;
						}),
						Commands.runOnce(() -> {
							((Swerve) drivetrainS).setCurrentModuleLimits(
									normalSpeeds);
							((Swerve) drivetrainS).setCurrentLimit(
									65);
							miloMad = false;
						}), () -> !miloMad));

		leftStickDrive.onTrue(drivetrainS.orientModules(Swerve.getXOrientations()));
		// rightStickDrive.whileTrue(new OrchestraC("rocky"));
		// VisionConstants.Controls.autoIntake
		// .whileTrue(new AimToAprilTag(drivetrainS, visionS, 18,
		// ApproachDirection.FRONT, true));

		// Button Board Controls

		if (Constants.currentMode == Mode.SIM) {
			/*testDPadUp.onTrue(new InstantCommand(() -> {
			  try {
			  System.out.println("Creating Algae");
			  fieldSimulation.addGamePiece(new
			  Reefscape2025FieldObjects.AlgaeBallOnManipulator(
			  frc.robot.utils.maths.TimeUtil.getLogTimeSeconds(), 999,
			  fieldSimulation.getMainDriveSimulation().getPose3d()));
			  } catch (Exception e) {
			  System.out.println("Failed to Create Algae");
			  }
			  }));
			  testDPadDown.onTrue(new InstantCommand(() -> {
			  try {
			  System.out.println("Creating Coral");
			  fieldSimulation.addGamePiece(new
			  Reefscape2025FieldObjects.ReefscapeCoralOnManipulator());
			  // superStructure.setCoralGamepieceState(CoralGamepieceState.HOPPER_STAGED);
			  } catch (Exception e) {
			  System.out.println("Failed to Create Algae");
			  }
			  }));*/
		}
	}
	// Interface for command factories
	public interface CommandFactory {
		Command generate();
	}

	/**
	 * Use this to pass the autonomous command to the main {@link Robot} class.
	 *
	 * @return the command to run in autonomous
	 */
	private record Preview(Command command, PathPlannerPath first) {}
    private volatile Preview preview;

    public PathPlannerPath firstSimulationPath(Command selected) throws Exception {
        Preview loaded = preview;
        if (loaded != null && loaded.command() == selected) return loaded.first();
        return com.pathplanner.lib.commands.PathPlannerAuto.getPathGroupFromAutoFile(selected.getName()).get(0);
    }

    public Command getAutonomousCommand() {
		// An example command will be run in autonomous
		return autoChooser.get();
	}

	private final java.util.Map<Command, String> autoNames = new java.util.IdentityHashMap<>();

	private void addAutoOption(boolean isDefault, String name, Command command) {
		autoNames.put(command, name);
		if (isDefault) autoChooser.addDefault(name, command);
		else autoChooser.add(name, command);
	}

	public String getAutoName() {
		return autoNames.get(autoChooser.get());
	}

	/**
	 * For SIMULATION ONLY, return the estimated current draw of the robot.
	 * 
	 * @return Current in amps.
	 */
	public static double[] getCurrentDraw() {

		return new double[] { Math.min(drivetrainS.getCurrent(), 200), flywheelS.getCurrent(), armS.getCurrent(), elevatorS.getCurrent() };
		// superStructure.getCurrent() };
	}

	private static void addNTCommands() {
		// Setup all SystemChecks
		for (SubsystemChecker subsystem : getAllSubsystems()) {
			subsystem.setupSystemCheck();
		}
		org.wpilib.tunable.Tunables.publish("SmartDashboard/SystemStatus/AllSystemsCheck", allSystemsCheck());
	}

	/**
	 * RUN EACH system's test command. Does NOT run any checks on vision.
	 * 
	 * @return a command with all of them in a sequence.
	 */
	public static Command allSystemsCheck() {
		return Commands.sequence(
				drivetrainS.getRunnableSystemCheckCommand(), flywheelS.getSystemCheckCommand(),
				armS.getSystemCheckCommand(), elevatorS.getSystemCheckCommand());

	}

	public static HashMap<String, Double> combineMaps(
			List<HashMap<String, Double>> maps) {
		HashMap<String, Double> combinedMap = new HashMap<>();
		// Iterate over the list of maps
		for (HashMap<String, Double> map : maps) {
			combinedMap.putAll(map);
		}
		return combinedMap;
	}

	public static HashMap<String, Double> getAllTemps() {
		// List of HashMaps
		List<HashMap<String, Double>> maps = List.of(drivetrainS.getTemps(), flywheelS.getTemps(), armS.getTemps(), elevatorS.getTemps());

		// Combine all maps
		HashMap<String, Double> combinedMap = combineMaps(maps);
		return combinedMap;
	}

	/**
	 * Checks EACH system's status (DOES NOT RUN THE TESTS)
	 * 
	 * @return true if ALL systems were good.
	 */
	public static boolean allSystemsOK() {
		return drivetrainS.getTrueSystemStatus() == SubsystemChecker.SystemStatus.OK
				&& flywheelS.getSystemStatus() == SubsystemChecker.SystemStatus.OK
				&& elevatorS.getSystemStatus() == SubsystemChecker.SystemStatus.OK
				&& armS.getSystemStatus() == SubsystemChecker.SystemStatus.OK;
	}

	public static Collection<ParentDevice> getOrchestraDevices() {

		Collection<ParentDevice> devices = new ArrayList<>();
		devices.addAll(drivetrainS.getDriveOrchestraDevices());
		devices.addAll(flywheelS.getOrchestraDevices());
		devices.addAll(elevatorS.getOrchestraDevices());
		devices.addAll(armS.getOrchestraDevices());
		return devices;
	}

	public static SubsystemChecker[] getAllSubsystems() {

		SubsystemChecker[] subsystems = new SubsystemChecker[4];
		switch (DriveConstants.driveType) {
			case SWERVE:
				subsystems[0] = (Swerve) drivetrainS;
				break;
			case MECANUM:
				subsystems[0] = (Mecanum) drivetrainS;
				break;
			case TANK:
				subsystems[0] = (Tank) drivetrainS;
				break;
		}
		subsystems[1] = flywheelS;
		subsystems[2] = elevatorS;
		subsystems[3] = armS;
		return subsystems;
	}

	public static void updateSimulationWorld() {
		if (fieldSimulation != null)
			fieldSimulation.updateSimulationWorld();
	}
}
