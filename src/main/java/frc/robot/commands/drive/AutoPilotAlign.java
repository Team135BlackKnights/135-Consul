package frc.robot.commands.drive;

import java.util.Set;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import java.util.List;
import java.util.Optional;

import org.littletonrobotics.junction.Logger;

import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import frc.robot.utils.autopilot.APTarget;
import frc.robot.utils.autopilot.Autopilot.APResult;

import org.wpilib.math.util.MathUtil;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.Units;
import org.wpilib.units.measure.Distance;
import org.wpilib.command3.Command;
import frc.robot.RobotContainer;
import frc.robot.subsystems.drive.DrivetrainS;
import frc.robot.utils.TriConsumer;
import frc.robot.utils.drive.DriveConstants;
import frc.robot.utils.drive.LocalADStarAK;

/**
 * AutoPilotAlign
 *
 * - If pathSupplier returns null or <2 poses, falls back to the single APTarget
 * passed in.
 * - Tune lookaheadMeters (2.0 recommended start).
 * - If your APTarget constructor signature differs, adjust
 * makeAPTargetFromPose(...) (marked).
 */
public class AutoPilotAlign implements Command {
	private final Set<Mechanism> requirements;

	@Override
	public String name() { return "AutoPilotAlign"; }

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

	@Override
	public void onCancel() { m_drivetrain.stopModules(); }

    private final LocalADStarAK adStar;
    private final TriConsumer<PathConstraints, GoalEndState, Pose2d> pathConsumer;
    private final APTarget m_finalTarget;
    private final GoalEndState goalEndState;
    private final DrivetrainS m_drivetrain;
    private final double lookaheadMeters;
    private boolean isFinished = false;
    private AimToRotation thetaControllerCommand;
    private Rotation2d desiredRotation;
    private frc.robot.utils.autopilot.Autopilot autopilot;
    private boolean tight;
    private double finishRadius = Double.NaN;
    private boolean handoff;
    private java.util.function.Supplier<PathConstraints> constraints = () -> DriveConstants.pathConstraints;

    public AutoPilotAlign finishAt(double radius, boolean handoff, java.util.function.Supplier<PathConstraints> constraints) {
        if (!Double.isFinite(radius) || radius <= 0) throw new IllegalArgumentException("Invalid finish radius");
        this.finishRadius = radius;
        this.handoff = handoff;
        this.constraints = constraints;
        return this;
    }

    public AutoPilotAlign(LocalADStarAK adStar, APTarget finalTarget, DrivetrainS drivetrain, double lookaheadMeters) {
        this.adStar = adStar;
        this.pathConsumer = adStar.pathConsumer();
        this.m_finalTarget = finalTarget;
        this.m_drivetrain = drivetrain;
        this.goalEndState = new GoalEndState(finalTarget.getVelocity(), finalTarget.getReference().getRotation());
        this.lookaheadMeters = lookaheadMeters;
        requirements = Set.of(drivetrain, DrivetrainS.headingFeedback);
    }

    private void reset() {
        isFinished = false;
        tight = false;
        autopilot = new frc.robot.utils.autopilot.Autopilot(DriveConstants.AutopilotConstants.kFastProfile);
        RobotContainer.userDrive = false;

        desiredRotation = m_drivetrain.getRotation2d();
        thetaControllerCommand = new AimToRotation(() -> desiredRotation, m_drivetrain, constraints.get());
        thetaControllerCommand.reset();

        // Set goal ONCE (unless the goal actually changes)
        adStar.setGoalPosition(m_finalTarget.getReference().getTranslation());
    }

    private void update() {
        Pose2d robotPose = m_drivetrain.getLookAheadPose();
        ChassisVelocities currentRobotRelative = m_drivetrain.getChassisVelocities();
        adStar.setStartPosition(robotPose.getTranslation());
        // get path from supplier
        pathConsumer.accept(constraints.get(), goalEndState, m_finalTarget.getReference());
        List<Pose2d> path = adStar.cachedPath;

        APTarget activeTarget;
        double remaining = robotPose.getTranslation().getDistance(m_finalTarget.getReference().getTranslation());
        if (path == null || path.size() < 2 || remaining <= lookaheadMeters) {
            activeTarget = m_finalTarget;
        } else {
            // compute lookahead pose and tangent
            Pose2d lookaheadPose = computeLookaheadPose(path, robotPose, lookaheadMeters);
            Rotation2d tangent = pathTangentAt(path, lookaheadPose);
            // create an APTarget around this lookahead (adapt constructor below if needed)
            activeTarget = makeAPTargetFromPose(lookaheadPose, Optional.of(tangent), m_finalTarget);
        }

        Rotation2d maskedRot = activeTarget.getReference().getRotation();
        Translation2d fieldRelativeVel = new Translation2d(
                currentRobotRelative.vx,
                currentRobotRelative.vy)
                .rotateBy(robotPose.getRotation());
        Translation2d maskedRobotRelativeVel = fieldRelativeVel.rotateBy(maskedRot.unaryMinus());

        ChassisVelocities maskedRobotRelative = new ChassisVelocities(
                maskedRobotRelativeVel.getX(),
                maskedRobotRelativeVel.getY(),
                currentRobotRelative.omega);
        Pose2d maskedPose = new Pose2d(
                robotPose.getTranslation(),
                maskedRot);
        boolean useTight = !handoff && remaining < lookaheadMeters;
        if (tight != useTight) {
            tight = useTight;
            autopilot = new frc.robot.utils.autopilot.Autopilot(tight
                    ? DriveConstants.AutopilotConstants.kTightProfile : DriveConstants.AutopilotConstants.kFastProfile);
        }
        APResult out = autopilot.calculate(maskedPose, maskedRobotRelative, activeTarget);

        ChassisVelocities fieldRelativeSpeeds = new ChassisVelocities(out.vx().baseUnitMagnitude(),
                out.vy().baseUnitMagnitude(), 0.0);
        ChassisVelocities robotRelativeFromField = frc.robot.utils.drive.ChassisVelocityUtil.fromFieldRelative(fieldRelativeSpeeds,
                m_drivetrain.getRotation2d());

        desiredRotation = goalEndState.rotation();
        thetaControllerCommand.update();

        // System.out.println("Execution time: " + (endTime - startTime) + " ms");

        m_drivetrain
                .setChassisVelocities(robotRelativeFromField.plus(new ChassisVelocities(0, 0, RobotContainer.angularSpeed)));
        Logger.recordOutput("RobotState/ActiveAutopilotTarget", activeTarget.getReference());
        Logger.recordOutput("RobotState/EndAutopilotTarget", m_finalTarget.getReference());
        isFinished = Double.isNaN(finishRadius)
                ? autopilot.atTarget(m_drivetrain.getPose(), m_finalTarget) && thetaControllerCommand.atGoal()
                : m_drivetrain.getPose().getTranslation().getDistance(m_finalTarget.getReference().getTranslation()) <= finishRadius;
    }

    @Override
	public void onExit() {
        if (!handoff) m_drivetrain.stopModules();
        thetaControllerCommand.onExit();
        RobotContainer.angleOverrider = Optional.empty();
        RobotContainer.angularSpeed = 0;
        RobotContainer.userDrive = true;
        Logger.recordOutput("RobotState/ActiveAutopilotTarget", new Pose2d(-50, -50, new Rotation2d()));
    }

    /**
     * Interpolate along path poses to find a pose approx lookaheadMeters ahead of
     * the closest point.
     */
    private Pose2d computeLookaheadPose(List<Pose2d> path, Pose2d robot, double lookahead) {
        // find index of closest pose
        int closestIdx = 0;
        double bestDist = Double.POSITIVE_INFINITY;
        for (int i = 0; i < path.size(); i++) {
            double d = path.get(i).getTranslation().getDistance(robot.getTranslation());
            if (d < bestDist) {
                bestDist = d;
                closestIdx = i;
            }
        }

        // accumulate forward distance until >= lookahead
        double acc = 0.0;
        for (int i = closestIdx; i < path.size() - 1; i++) {
            Translation2d a = path.get(i).getTranslation();
            Translation2d b = path.get(i + 1).getTranslation();
            double seg = a.getDistance(b);
            if (acc + seg >= lookahead) {
                double remain = lookahead - acc;
                double t = (seg == 0.0) ? 0.0 : (remain / seg);
                // linear interp for translation & use heading interpolation for rotation
                Translation2d interpTrans = a.plus(b.minus(a).times(t));
                Rotation2d r1 = path.get(i).getRotation();
                Rotation2d r2 = path.get(i + 1).getRotation();
                Rotation2d interpRot = new Rotation2d(
                        MathUtil.lerp(r1.getCos(), r2.getCos(), t),
                        MathUtil.lerp(r1.getSin(), r2.getSin(), t));
                return new Pose2d(interpTrans, interpRot);
            } else {
                acc += seg;
            }
        }

        // if we ran out of path, return final pose
        return path.get(path.size() - 1);
    }

    private Rotation2d pathTangentAt(List<Pose2d> path, Pose2d pose) {
        // find the segment whose midpoint is closest
        int bestIdx = 0;
        double bestDist = Double.POSITIVE_INFINITY;
        for (int i = 0; i < path.size() - 1; i++) {
            Translation2d mid = path.get(i).getTranslation().plus(path.get(i + 1).getTranslation()).div(2.0);
            double d = mid.getDistance(pose.getTranslation());
            if (d < bestDist) {
                bestDist = d;
                bestIdx = i;
            }
        }
        Translation2d dir = path.get(Math.min(bestIdx + 1, path.size() - 1)).getTranslation()
                .minus(path.get(bestIdx).getTranslation());
        return dir.getAngle().orElse(Rotation2d.ZERO);
    }

    private APTarget makeAPTargetFromPose(Pose2d lookaheadPose, Optional<Rotation2d> entryAngle, APTarget fallback) {
        double desiredEndV = fallback.getVelocity();

        Rotation2d entryAng = entryAngle.orElse(new Rotation2d(0.0));
        Distance rotationRadius = fallback.getRotationRadius().orElse(Units.Centimeters.of(10));
        return new APTarget(lookaheadPose).withEntryAngle(entryAng).withVelocity(desiredEndV)
                .withRotationRadius(rotationRadius);
    }
}
