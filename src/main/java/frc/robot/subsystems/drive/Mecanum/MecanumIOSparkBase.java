// IO implementation creation files are from
// http://github.com/Mechanical-Advantage
// Be sure to understand how it creates the "inputs" variable and edits it!
package frc.robot.subsystems.drive.Mecanum;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.Executor;
import java.util.concurrent.Executors;

import org.littletonrobotics.junction.Logger;

import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.ResetMode;
import com.revrobotics.PersistMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.ClosedLoopConfig;
import com.revrobotics.spark.config.MAXMotionConfig;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkClosedLoopController;
import org.wpilib.math.util.Units;
import frc.robot.utils.drive.DriveConstants;
import frc.robot.utils.drive.DriveConstants.MotorVendor;
import frc.robot.utils.drive.DriveConstants.TrainConstants;
import frc.robot.utils.drive.Sensors.GyroIO;
import frc.robot.utils.drive.Sensors.GyroIOInputsAutoLogged;
import frc.robot.utils.selfCheck.SelfChecking;
import frc.robot.utils.selfCheck.drive.SelfCheckingSparkBase;

public class MecanumIOSparkBase implements MecanumIO {

	private static final double GEAR_RATIO = DriveConstants.TrainConstants.kDriveMotorGearRatioLow;
	private static final double KP = DriveConstants.overallDriveMotorConstantContainer
			.getP();
	private static final double KD = DriveConstants.overallDriveMotorConstantContainer
			.getD();
	private final SparkBaseConfig sparkConfig;
	private final SparkBase frontLeft;
	private final SparkBase frontRight;
	private final SparkBase backLeft;
	private final SparkBase backRight;
	private final RelativeEncoder frontLeftEncoder;
	private final RelativeEncoder frontRightEncoder;
	private final RelativeEncoder backLeftEncoder;
	private final RelativeEncoder backRightEncoder;
	private final SparkClosedLoopController frontLeftPID;
	private final SparkClosedLoopController frontRightPID;
	private final SparkClosedLoopController backLeftPID;
	private final SparkClosedLoopController backRightPID;
	private final GyroIO gyroIO;
	private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
	private static final Executor currentExecutor = Executors
			.newFixedThreadPool(8);

	public MecanumIOSparkBase(GyroIO gyroIO) {
		this.gyroIO = gyroIO;
		if (DriveConstants.robotMotorController == MotorVendor.NEO_SPARK_MAX) {
			frontLeft = new SparkMax(DriveConstants.drivetrainPort, DriveConstants.kFrontLeftDrivePort,
					MotorType.kBrushless);
			frontRight = new SparkMax(DriveConstants.drivetrainPort, DriveConstants.kFrontRightDrivePort,
					MotorType.kBrushless);
			backLeft = new SparkMax(DriveConstants.drivetrainPort, DriveConstants.kBackLeftDrivePort,
					MotorType.kBrushless);
			backRight = new SparkMax(DriveConstants.drivetrainPort, DriveConstants.kBackRightDrivePort,
					MotorType.kBrushless);
			sparkConfig = new SparkMaxConfig();
		} else {
			frontLeft = new SparkFlex(DriveConstants.drivetrainPort, DriveConstants.kFrontLeftDrivePort,
					MotorType.kBrushless);
			frontRight = new SparkFlex(DriveConstants.drivetrainPort, DriveConstants.kFrontRightDrivePort,
					MotorType.kBrushless);
			backLeft = new SparkFlex(DriveConstants.drivetrainPort, DriveConstants.kBackLeftDrivePort,
					MotorType.kBrushless);
			backRight = new SparkFlex(DriveConstants.drivetrainPort, DriveConstants.kBackRightDrivePort,
					MotorType.kBrushless);
			sparkConfig = new SparkFlexConfig();
		}

		frontLeft.setCANTimeout(250);
		frontRight.setCANTimeout(250);
		backLeft.setCANTimeout(250);
		backRight.setCANTimeout(250);
		sparkConfig.inverted(DriveConstants.kFrontLeftDriveReversed);
		sparkConfig.voltageCompensation(12);
		sparkConfig.smartCurrentLimit(DriveConstants.kMaxDriveCurrent);
		sparkConfig.idleMode(IdleMode.kBrake);
		frontLeftEncoder = frontLeft.getEncoder();
		frontRightEncoder = frontRight.getEncoder();
		backLeftEncoder = backLeft.getEncoder();
		backRightEncoder = backRight.getEncoder();
		frontLeftPID = frontLeft.getClosedLoopController();
		frontRightPID = frontRight.getClosedLoopController();
		backLeftPID = backLeft.getClosedLoopController();
		backRightPID = backRight.getClosedLoopController();
		ClosedLoopConfig loopConfig = new ClosedLoopConfig();
		loopConfig.d(KD);
		loopConfig.p(KP);
		MAXMotionConfig MaxMotionConfig = new MAXMotionConfig();
		MaxMotionConfig.cruiseVelocity(Units.radiansPerSecondToRotationsPerMinute(TrainConstants.kMaxAngularSpeedRadiansPerSecond));
		sparkConfig.apply(loopConfig);
		frontLeft.configure(sparkConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
		sparkConfig.inverted(DriveConstants.kFrontRightDriveReversed);
		frontRight.configure(sparkConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
		sparkConfig.inverted(DriveConstants.kBackLeftDriveReversed);
		backLeft.configure(sparkConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
		sparkConfig.inverted(DriveConstants.kBackRightDriveReversed);
		backRight.configure(sparkConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
		

	}

	@Override
	public void updateInputs(MecanumIOInputs inputs) {
		inputs.leftFrontPositionRad = Units
				.rotationsToRadians(frontLeftEncoder.getPosition().get() / GEAR_RATIO);
		inputs.leftFrontVelocityRadPerSec = Units
				.rotationsPerMinuteToRadiansPerSecond(
						frontLeftEncoder.getVelocity().get() / GEAR_RATIO);
		inputs.leftFrontAppliedVolts = frontLeft.getAppliedOutput().get()
				* frontLeft.getBusVoltage().get();
		inputs.leftBackPositionRad = Units
				.rotationsToRadians(backLeftEncoder.getPosition().get() / GEAR_RATIO);
		inputs.leftBackVelocityRadPerSec = Units
				.rotationsPerMinuteToRadiansPerSecond(
						backLeftEncoder.getVelocity().get() / GEAR_RATIO);
		inputs.leftBackAppliedVolts = backLeft.getAppliedOutput().get()
				* backLeft.getBusVoltage().get();
		inputs.leftCurrentAmps = new double[] { frontLeft.getOutputCurrent().get(),
				backLeft.getOutputCurrent().get()
		};
		inputs.frontLeftDriveTemp = frontLeft.getMotorTemperature().get();
		inputs.backLeftDriveTemp = backLeft.getMotorTemperature().get();
		inputs.rightFrontPositionRad = Units
				.rotationsToRadians(frontRightEncoder.getPosition().get() / GEAR_RATIO);
		inputs.rightFrontVelocityRadPerSec = Units
				.rotationsPerMinuteToRadiansPerSecond(
						frontRightEncoder.getVelocity().get() / GEAR_RATIO);
		inputs.rightFrontAppliedVolts = frontRight.getAppliedOutput().get()
				* frontRight.getBusVoltage().get();
		inputs.rightBackPositionRad = Units
				.rotationsToRadians(backRightEncoder.getPosition().get() / GEAR_RATIO);
		inputs.rightBackVelocityRadPerSec = Units
				.rotationsPerMinuteToRadiansPerSecond(
						backRightEncoder.getVelocity().get() / GEAR_RATIO);
		inputs.rightBackAppliedVolts = backRight.getAppliedOutput().get()
				* backRight.getBusVoltage().get();
		inputs.rightCurrentAmps = new double[] { frontRight.getOutputCurrent().get(),
				backRight.getOutputCurrent().get()
		};
		inputs.frontRightDriveTemp = frontRight.getMotorTemperature().get();
		inputs.backRightDriveTemp = backRight.getMotorTemperature().get();
		gyroIO.updateInputs(gyroInputs);
		Logger.processInputs("Gyro", gyroInputs);
		inputs.gyroConnected = gyroInputs.connected;
		inputs.gyroYaw = gyroInputs.yawPosition;
		inputs.collisionDetected = gyroInputs.collisionDetected;
	}

	@Override
	public void reset() { gyroIO.reset(); }

	@Override
	public void setVoltage(double frontLeftVolts, double frontRightVolts,
			double backLeftVolts, double backRightVolts) {
		frontLeft.setVoltage(frontLeftVolts);
		frontRight.setVoltage(frontRightVolts);
		backLeft.setVoltage(backLeftVolts);
		backRight.setVoltage(backRightVolts);
	}

	@Override
	public void setVelocity(double frontLeftRadPerSec,
			double frontRightRadPerSec, double backLeftRadPerSec,
			double backRightRadPerSec, double frontLeftFFVolts,
			double frontRightFFVolts, double backLeftFFVolts,
			double backRightFFVolts) {
		if (DriveConstants.enablePID) {
			frontLeftPID.setSetpoint(
					Units.radiansPerSecondToRotationsPerMinute(
							frontLeftRadPerSec * GEAR_RATIO),
					ControlType.kMAXMotionVelocityControl, ClosedLoopSlot.kSlot0, frontLeftFFVolts);
			frontRightPID.setSetpoint(
					Units.radiansPerSecondToRotationsPerMinute(
							frontRightRadPerSec * GEAR_RATIO),
					ControlType.kMAXMotionVelocityControl, ClosedLoopSlot.kSlot0, frontRightFFVolts);
			backLeftPID.setSetpoint(
					Units.radiansPerSecondToRotationsPerMinute(
							backLeftRadPerSec * GEAR_RATIO),
					ControlType.kMAXMotionVelocityControl, ClosedLoopSlot.kSlot0, backLeftFFVolts);
			backRightPID.setSetpoint(
					Units.radiansPerSecondToRotationsPerMinute(
							backRightRadPerSec * GEAR_RATIO),
					ControlType.kMAXMotionVelocityControl, ClosedLoopSlot.kSlot0, backRightFFVolts);
		}else{
			setVoltage(convertRadPerSecondToVoltage(frontLeftRadPerSec), convertRadPerSecondToVoltage(frontRightRadPerSec), convertRadPerSecondToVoltage(backLeftRadPerSec), convertRadPerSecondToVoltage(backRightRadPerSec));
		}
	}

	/** Converts radians per second into voltage that will achieve that value in a motor.
	 * Takes the angular velocity of the motor (radPerSec),
	 * divides by the theoretical max angular speed (max linear speed / wheel radius)
	 * and multiplies by 12 (the theoretical standard voltage)  
	 * @param radPerSec radians per second of the motor
	 * @return the voltage that should be sent to the motor
	 */
	public double convertRadPerSecondToVoltage(double radPerSec) {
		return 12*radPerSec*(TrainConstants.kWheelDiameter.get()/2)/DriveConstants.kMaxSpeedMetersPerSecond; 

	}

	@Override
	public void setCurrentLimit(int amps) {
		currentExecutor.execute(() -> {
			sparkConfig.smartCurrentLimit(amps);
			frontLeft.configure(sparkConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
			frontRight.configure(sparkConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
			backLeft.configure(sparkConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
			backRight.configure(sparkConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
		});
		Logger.recordOutput("Mecanum/CurrentLimit", amps);
	}

	@Override
	public List<SelfChecking> getSelfCheckingHardware() {
		List<SelfChecking> hardware = new ArrayList<SelfChecking>();
		hardware.addAll(gyroIO.getSelfCheckingHardware());
		hardware.add(new SelfCheckingSparkBase("FrontLeftDrive", frontLeft));
		hardware.add(new SelfCheckingSparkBase("BackLeftDrive", backLeft));
		hardware.add(new SelfCheckingSparkBase("FrontRightDrive", frontRight));
		hardware.add(new SelfCheckingSparkBase("BackRightDrive", backRight));
		return hardware;
	}
}
