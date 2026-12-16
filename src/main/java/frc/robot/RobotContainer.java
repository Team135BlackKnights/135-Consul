// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.
package frc.robot;

import frc.robot.utils.drive.PathPlannerAdapter;
import org.wpilib.command3.button.CommandNiDsXboxController;
import frc.robot.commands.FeedForwardCharacterization;
import frc.robot.commands.StaticCharacterization;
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
import com.pathplanner.lib.pathfinding.Pathfinding;
import com.pathplanner.lib.util.PPLibTelemetry;

import java.io.File;
import java.util.ArrayList;
import java.util.Collection;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

import com.pathplanner.lib.path.PathPlannerPath;

import org.wpilib.util.Pair;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.DifferentialDriveKinematics;
import org.wpilib.math.kinematics.MecanumDriveKinematics;
import org.wpilib.driverstation.*;
import org.wpilib.system.Filesystem;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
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
	final Map<String, Command> autos = new java.util.LinkedHashMap<>();
    private final Command motionWarmup;
    public void cancelWarmup() {
        Scheduler.getDefault().cancel(motionWarmup);
    }
	public static final LoggableTunedNumber humanPlayerWaitTime = new LoggableTunedNumber(
			"AutoToggles/HumanPlayerWaitTime", .425, TuningConstants.isTuningMacros);
	// [Map<String,>,]
	public static TouchboardAutoFactory touchboardAutoFactory;
	public static final CommandNiDsXboxController driver = new CommandNiDsXboxController(0);
	public static final CommandNiDsXboxController operator = new CommandNiDsXboxController(1);
	private static final CommandNiDsXboxController tester = new CommandNiDsXboxController(5);
	public static final DriverStationHID dsHIDHandler = new DriverStationHID(2);
	public static Optional<Rotation2d> angleOverrider = Optional.empty();
	public static double angularSpeed = 0;
	public static double xSpeed = 0;
	public static double ySpeed = 0;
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
	private Command lastAuto;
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
		Pathfinding.setPathfinder(pathFinder);
		// algaeScorer.setDefaultCommand(new AlgaeScorerC(algaeScorer));
		// superStructureNotifier = new Notifier(superStructure::periodic);
		// superStructureNotifier.startPeriodic(.01);
		// Add all the auto commands to the auto builder

		// Make sure to watch your flipped poses. Our custom DriveToPose and all of
		// those do NOT auto flip for red.
		// The pinned PathPlanner release only accepts Choreo trajectory format
		// version 1. Keep the 2026 v2/v3 trajectories in deploy for later conversion,
		// but do not load them until a compatible Choreo/PathPlanner release exists.
		// precalculateAllStartAndEndChoreos();

		if (Constants.isCompetition) {
			PPLibTelemetry.enableCompetitionMode();
		}

		motionWarmup = PathPlannerAdapter.warmup();
		if (org.wpilib.driverstation.RobotState.isDisabled()) Scheduler.getDefault().schedule(motionWarmup);

		if (!AutoBuilder.isConfigured()) {
			throw new RuntimeException(
					"AutoBuilder must be configured before registering autonomous modes");
		}
		// Avoid scanning legacy .auto files that reference unsupported 2026 Choreo
		// trajectories. Register compatible files here with addPathAuto(file).
		autos.put("DynamicPathing", drivetrainS.run(c -> c.await(PosePlotterUtil.getAuto()))
				.whenExited(drivetrainS::stopModules).named("DynamicPathing"));
		Command wheel = new WheelRadiusCharacterization(drivetrainS, WheelRadiusCharacterization.Direction.CLOCKWISE);
		if (drivetrainS instanceof Swerve swerve) {
			wheel = swerve.orientModules(Swerve.getCircleOrientations()).andThen(wheel).named("DRIVE wheel radius characterization");
		}
		autos.put("Wheel Radius Characterization", wheel);
		addCharacterization("Drive Static Characterization",
				new StaticCharacterization(drivetrainS, drivetrainS::runCharacterization,
						drivetrainS::getCharacterizationVelocity), drivetrainS::endCharacterization);
		addCharacterization("Drive FeedForward Characterization",
				new FeedForwardCharacterization(drivetrainS, drivetrainS::runCharacterization,
						drivetrainS::getCharacterizationVelocity, () -> false), drivetrainS::endCharacterization);
		addCharacterization("Flywheel Static Characterization",
				new StaticCharacterization(flywheelS, flywheelS::runVolts, flywheelS::getCharacterizationVelocity),
				flywheelS::endCharacterization);
		addCharacterization("Flywheel Characterization",
				new FeedForwardCharacterization(flywheelS, flywheelS::runVolts, flywheelS::getCharacterizationVelocity,
						() -> false), flywheelS::endCharacterization);
		addCharacterization("Single Jointed Arm Static Characterization",
				new StaticCharacterization(armS, armS::runVolts, armS::getCharacterizationVelocity),
				armS::endCharacterization);
		addCharacterization("Single Jointed Arm Characterization",
				new FeedForwardCharacterization(armS, armS::runVolts, armS::getCharacterizationVelocity,
						armS::isCharacterizationInLimit), armS::endCharacterization);
		addCharacterization("Elevator Static Characterization",
				new StaticCharacterization(elevatorS, elevatorS::runVolts, elevatorS::getCharacterizationVelocity),
				elevatorS::endCharacterization);
		addCharacterization("Elevator Characterization",
				new FeedForwardCharacterization(elevatorS, elevatorS::runVolts, elevatorS::getCharacterizationVelocity,
						elevatorS::isCharacterizationInLimit), elevatorS::endCharacterization);
		org.wpilib.tunable.Tunables.publish("SmartDashboard/Field", field);
		addNTCommands();
	}

	public Optional<Rotation2d> getRotationTargetOverride() {
		// Some condition that should decide if we want to override rotation
		return angleOverrider;
	}
	void configureBindings() {
		drivetrainS.setDefaultCommand(new DrivetrainC(drivetrainS));
		flywheelS.setDefaultCommand(new FlywheelC(flywheelS));
		operator.leftBumper().whileTrue(flywheelS.runRepeatedly(() -> flywheelS.setRPM(4000))
				.whenExited(() -> flywheelS.setRPM(0)).named("Flywheel 4000"));
		operator.a().onTrue(armS.run(c -> armS.setState(armS.createState(Math.toRadians(45)))).named("Arm 45 degrees"));
		operator.b().onTrue(armS.run(c -> armS.setState(armS.createState(0))).named("Arm zero"));
		operator.x().onTrue(elevatorS.run(c -> elevatorS.setState(elevatorS.createState(
				org.wpilib.math.util.Units.feetToMeters(2)))).named("Elevator two feet"));
		operator.y().onTrue(elevatorS.run(c -> elevatorS.setState(elevatorS.createState(0))).named("Elevator zero"));
		armS.setDefaultCommand(new SingleJointedArmC(armS));
		elevatorS.setDefaultCommand(new ElevatorC(elevatorS));
		driver.x().and(tester.a().or(tester.b()).or(tester.x()).or(tester.y()).negate())
				.onTrue(drivetrainS.run(c -> drivetrainS.zeroHeading()).named("Zero gyro"));
		driver.start().onTrue(Command.noRequirements(c -> {
			if (org.wpilib.driverstation.RobotState.isTeleopEnabled())
				DriveConstants.autoAvoidance = !DriveConstants.autoAvoidance;
		}).named("Toggle avoidance"));
		driver.a().whileTrue(drivetrainS.run(c -> c.await(PathFinder.goToPose(
				alignmentTarget(), () -> DriveConstants.pathConstraints, drivetrainS, false, 2, .5, .05)))
				.named("Pathfind and align"));
		driver.b().whileTrue(drivetrainS.run(c -> c.await(PathFinder.goToAutoPilotPose(pathFinder,
				new frc.robot.utils.autopilot.APTarget(alignmentTarget()), drivetrainS, () -> DriveConstants.pathConstraints, 1, .02)))
				.named("AutoPilot alignment"));
		if (drivetrainS instanceof Swerve swerve) {
			driver.leftStick().onTrue(swerve.orientModules(Swerve.getXOrientations()));
			driver.getHID().povRight().onTrue(swerve.run(c -> {
				miloMad = !miloMad;
				swerve.setCurrentModuleLimits(miloMad
						? new ModuleLimits(normalSpeeds.maxDriveVelocity(), 99, normalSpeeds.maxSteeringVelocity())
						: normalSpeeds);
				swerve.setCurrentLimit(miloMad ? 999 : 65);
			}).named("Toggle module limits"));
		}
	}

	private Pose2d alignmentTarget() {
		return GeomUtil.apply(new Pose2d(8, 3.5, Rotation2d.fromDegrees(-45)), false);
	}
	private void addCharacterization(String name, Command command, Runnable cleanup) {
		autos.put(name, Command.requiring(command.requirements()).executing(c -> c.await(command))
				.whenExited(cleanup).named(name));
	}

	void clearPreview() {
		lastAuto = null;
		field.getObject("path").setPoses(List.of());
		Logger.recordOutput("RobotState/autoPath", new Pose2d[0]);
	}

	private final Map<Command, String> pathFiles = new java.util.IdentityHashMap<>();
	private PathPlannerPath firstPath;

	public void addPathAuto(String file) {
		Command command = PathPlannerAdapter.auto(file, drivetrainS);
		pathFiles.put(command, file);
		autos.put(file, command);
	}

	boolean isPathAuto(Command command) { return pathFiles.containsKey(command); }

	void preview(Command command) {
		if (lastAuto == command) return;
		lastAuto = command;
		firstPath = null;
		List<Pose2d> poses = List.of();
		if (isPathAuto(command)) {
			try {
				var paths = com.pathplanner.lib.commands.PathPlannerAuto.getPathGroupFromAutoFile(pathFiles.get(command));
				if (!paths.isEmpty()) firstPath = paths.getFirst();
				poses = paths.stream().flatMap(path -> path.getPathPoses().stream()).toList();
			} catch (Exception e) {
				DriverStationErrors.reportWarning("Cannot preview " + command.name() + ": " + e.getMessage(), false);
			}
		}
		Logger.recordOutput("RobotState/autoPath", poses.toArray(Pose2d[]::new));
		field.getObject("path").setPoses(poses);
	}

	PathPlannerPath firstSimulationPath(Command command) {
		preview(command);
		return firstPath;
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
		SubsystemChecker.publishCheck("SystemStatus/AllSystemsCheck", allSystemsCheck());
	}

	/**
	 * RUN EACH system's test command. Does NOT run any checks on vision.
	 *
	 * @return a command with all of them in a sequence.
	 */
	public static Command allSystemsCheck() {
		return Command.sequence(
				drivetrainS.getRunnableSystemCheckCommand(), flywheelS.getSystemCheckCommand(),
				armS.getSystemCheckCommand(), elevatorS.getSystemCheckCommand()).named("All systems check");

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
