package frc.robot.commands.drive;

import java.util.Set;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.Units;
import org.wpilib.system.Timer;
import org.wpilib.command3.Command;
import frc.robot.Constants.Mode;
import frc.robot.Constants.TuningConstants;
import frc.robot.Constants;
import frc.robot.RobotContainer;
import frc.robot.subsystems.drive.DrivetrainS;
import frc.robot.utils.GeomUtil;
import frc.robot.utils.LoggableTunedNumber;
import frc.robot.utils.drive.DriveConstants;

import org.littletonrobotics.junction.Logger;

import java.util.Optional;
import java.util.function.Supplier;

public class DriveToLine implements Command {

	@Override
	public String name() { return "DriveToLine"; }

	@Override
	public Set<Mechanism> requirements() { return Set.of(drive, DrivetrainS.headingFeedback); }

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
    private final Supplier<Translation2d> pointA;
    private final Supplier<Translation2d> pointB;
    private final double tolerance;
    private double timeout = -1;
    private final ProfiledPIDController driveController;
    private final Supplier<Rotation2d> rotationGoal;
    private final Supplier<String> corner;
    private AimToRotation thetaControllerCommand;
    private DrivetrainC userControlCommand;
    private boolean hasGottenCoral;
    private Translation2d[] possiblePoints;
    private Timer timeoutTimer = new Timer();
    private boolean isFinished= false;
    // allow live updating via LoggableTunedNumbers
    private static final LoggableTunedNumber driveKp = new LoggableTunedNumber(
            "DriveToLine/DriveKp");
    private static final LoggableTunedNumber driveKd = new LoggableTunedNumber(
            "DriveToLine/DriveKd");
    private static final LoggableTunedNumber driveTolerance = new LoggableTunedNumber(
            "DriveToLine/DriveTolerance");
    // Default the TunedNumbers on boot
    static {
        driveKp.initDefault(2, TuningConstants.isTuningMacros);
        driveKd.initDefault(0.0, TuningConstants.isTuningMacros);

        driveTolerance.initDefault(Units.inchesToMeters(1.5), TuningConstants.isTuningMacros);
    }

    public DriveToLine(DrivetrainS drive, Supplier<Translation2d> pointA, Supplier<Translation2d> pointB,
            double tolerance, Supplier<Rotation2d> rotationGoal, Supplier<String> corner) {
        this.drive = drive;
        this.pointA = pointA;
        this.pointB = pointB;
        this.corner = corner;
        this.tolerance = tolerance;
        this.rotationGoal = rotationGoal;
        this.driveController = new ProfiledPIDController(driveKp.get(), 0.0, driveKd.get(),
                new TrapezoidProfile.Constraints(DriveConstants.pathConstraints.maxVelocityMPS(), 3.0));
    }

    public DriveToLine(DrivetrainS drive, Supplier<Translation2d> pointA, Supplier<Translation2d> pointB,
            double tolerance, double timeout, Supplier<Rotation2d> rotationGoal, Supplier<String> corner) {
        this.drive = drive;
        this.pointA = pointA;
        this.pointB = pointB;
        this.corner = corner;
        this.tolerance = tolerance;
        this.timeout = timeout;
        this.rotationGoal = rotationGoal;
        this.driveController = new ProfiledPIDController(driveKp.get(), 0.0, driveKd.get(),
                new TrapezoidProfile.Constraints(DriveConstants.pathConstraints.maxVelocityMPS(), 3.0));
    }
    private void reset() {
        isFinished = false;
        var translation = drive.getLookAheadPose().getTranslation();
        driveController.reset(translation.getDistance(getClosestPoint(translation, pointA.get(), pointB.get())));
        thetaControllerCommand = new AimToRotation(rotationGoal, drive, DriveConstants.pathConstraints);
        thetaControllerCommand.reset();
        userControlCommand = new DrivetrainC(drive);

        hasGottenCoral = false;
            possiblePoints = null; //TODO
        if (timeout != -1 && timeout != 999){
            timeoutTimer.reset();
            timeoutTimer.start();
        }
    }

    public static Translation2d getClosestPoint(Translation2d currentPose, Translation2d start, Translation2d end) {
        var segment = end.minus(start);
        double length = segment.getNorm();
        if (length == 0) return start;
        var offset = currentPose.minus(start);
        double projection = (offset.getX() * segment.getX() + offset.getY() * segment.getY()) / (length * length);
        return start.plus(segment.times(Math.clamp(projection, 0, 1)));
    }

    private void update() {
        RobotContainer.currentPath = "DRIVE_TO_LINE";
        var currentPose = drive.getLookAheadPose().getTranslation();
        var start = pointA.get();
        var end = pointB.get();
        thetaControllerCommand.update();
        Translation2d closestPoint;
        if (possiblePoints != null) {
            double minDistance = Double.MAX_VALUE;
            closestPoint = possiblePoints[0];
            for (Translation2d point : possiblePoints) {
                double distance = currentPose.getDistance(point);
                if (distance < minDistance) {
                    minDistance = distance;
                    closestPoint = point;
                }
            }
        } else {
            closestPoint = getClosestPoint(currentPose, start, end);
        }

        double distanceToLine = currentPose.getDistance(closestPoint);

        boolean withinTolerance = distanceToLine < tolerance;
        Rotation2d angleToTarget = currentPose.minus(closestPoint).getAngle().orElse(Rotation2d.ZERO);
        double driveVelocityScalar = driveController.calculate(distanceToLine, 0.0);

        Translation2d driveVelocity = new Pose2d(new Translation2d(), angleToTarget)
                .transformBy(GeomUtil.translationToTransform(driveVelocityScalar, 0.0))
                .getTranslation();
        if (!withinTolerance) {
            RobotContainer.userDrive = false;
            RobotContainer.xSpeed = 0;
            RobotContainer.ySpeed = 0;
            RobotContainer.withinLineTolerance = false;
            drive.setChassisVelocities(frc.robot.utils.drive.ChassisVelocityUtil.fromFieldRelative(
                    driveVelocity.getX(), driveVelocity.getY(), RobotContainer.angularSpeed,
                    drive.getLookAheadPose().getRotation()));

        } else {
            if (timeoutTimer.isRunning()){
                if (timeoutTimer.hasElapsed(timeout)){
                    isFinished = true;
                }
            }
            RobotContainer.userDrive = true;
            RobotContainer.withinLineTolerance = true;
            RobotContainer.xSpeed = driveVelocity.getX();
            RobotContainer.ySpeed = driveVelocity.getY();
            userControlCommand.update();
            // if in sim, gimme game piece
            if (Constants.currentMode == Mode.SIM && !hasGottenCoral) {
                hasGottenCoral = true;

            }
        }
        Logger.recordOutput("Drive/DriveToLine/DistanceError", distanceToLine);
        Logger.recordOutput("Drive/DriveToLine/DistanceSetpoint", driveController.getSetpoint().position);
        Logger.recordOutput("Drive/DriveToLine/ClosestPoint", new Pose2d(closestPoint, drive.getPose().getRotation()));
    }

    @Override
	public void onExit() {
        timeoutTimer.stop();
        RobotContainer.currentPath = "";
        RobotContainer.withinLineTolerance = false;
        RobotContainer.userDrive = true;
        RobotContainer.xSpeed = 0;
        RobotContainer.ySpeed = 0;
        if (thetaControllerCommand != null) {
            thetaControllerCommand.onExit();
        }
        RobotContainer.angleOverrider = Optional.empty();
        RobotContainer.angularSpeed = 0;

        drive.stopModules();
    }
}
