package frc.robot.commands.drive.vision;

import frc.robot.subsystems.drive.DrivetrainS;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionIO.CameraID;
import frc.robot.utils.GeomUtil;
import frc.robot.utils.drive.DriveConstants;
import frc.robot.utils.maths.TimeUtil;
import frc.robot.utils.vision.VisionConstants;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.ChassisVelocities;

public final class ObjectIntakeAssist {
    public record Settings(boolean rear, double maxAge, double strength, double wallDistance,
            double wallSpeed, double maxApproach, double turnGain, double captureRadius) {
        public Settings {
            if (!(maxAge > 0 && strength >= 0 && strength <= 1 && wallDistance >= 0 && wallSpeed >= 0
                    && maxApproach > 0 && turnGain > 0 && captureRadius >= 0
                    && Double.isFinite(maxAge + strength + wallDistance + wallSpeed + maxApproach + turnGain + captureRadius)))
                throw new IllegalArgumentException("Invalid intake assist settings");
        }
        public static Settings defaults() { return new Settings(false, .5, .5, .9, 1.2, 2, 3, .3); }
    }

    private final DrivetrainS drive;
    private final Vision vision;
    private final CameraID camera;
    private final int classId;
    private final Settings settings;
    private Translation2d lastPoint;
    private double lastTime = Double.NEGATIVE_INFINITY;

    public void reset() {
        lastPoint = null;
        lastTime = Double.NEGATIVE_INFINITY;
        Logger.recordOutput("Drive/AutoIntakeAssist/HasTarget", false);
    }

    public ObjectIntakeAssist(DrivetrainS drive, Vision vision, CameraID camera, int classId, Settings settings) {
        this.drive = drive;
        this.vision = vision;
        this.camera = camera;
        this.classId = classId;
        this.settings = settings;
    }

    public DrivetrainS drive() { return drive; }
    public ChassisVelocities assist(ChassisVelocities driver) { return calculate(driver, false); }
    public void approach() { drive.setChassisVelocities(calculate(new ChassisVelocities(), true)); }

    private ChassisVelocities calculate(ChassisVelocities input, boolean automatic) {
        var candidate = vision.getPreferredObjDetectObservation(camera, classId);
        Pose2d pose = drive.getLookAheadPose();
        double now = TimeUtil.getLogTimeSeconds();
        if (pose == null || !Double.isFinite(now)) return lost(input);
        if (candidate.isPresent()) {
            var item = candidate.get();
            var obs = item.observation();
            if (obs == null || !(obs.timestamp() <= now && now - obs.timestamp() <= settings.maxAge
                    && obs.distanceMeters() > 0 && Double.isFinite(obs.distanceMeters()))) return lost(input);
            if (obs.timestamp() > lastTime) {
                lastPoint = GeomUtil.projectObjectObservationToField(pose, VisionConstants.cameras[camera.ordinal()].getPose().get(),
                        obs.tx(), obs.ty(), obs.distanceMeters());
                lastTime = obs.timestamp();
            }
            Logger.recordOutput("Drive/AutoIntakeAssist/ClusterCount", item.clusterCount());
            Logger.recordOutput("Drive/AutoIntakeAssist/ClusterScore", item.clusterScore());
        }
        double age = now - lastTime;
        if (lastPoint == null || age < 0 || age > settings.maxAge) return lost(input);
        var point = lastPoint;
        var delta = point.minus(pose.getTranslation()).rotateBy(pose.getRotation().unaryMinus());
        double distance = delta.getNorm();
        if (!Double.isFinite(distance) || distance < 1e-6) return lost(input);
        double sign = settings.rear ? -1 : 1;
        double error = Math.atan2(sign * delta.getY(), sign * delta.getX());
        double maxTurn = DriveConstants.kMaxTurningSpeedRadPerSec;
        double turn = Math.clamp(settings.turnGain * error, -maxTurn, maxTurn);
        double speed = automatic ? 2 * Math.max(0, distance - settings.captureRadius) : Math.hypot(input.vx, input.vy);
        speed = Math.min(speed, Math.min(settings.maxApproach, DriveConstants.kMaxSpeedMetersPerSecond));
        double blend = automatic ? 1 : settings.strength;
        double vx = input.vx * (1 - blend) + blend * sign * speed * Math.max(0, Math.cos(error));
        double vy = automatic ? 0 : input.vy;
        double magnitude = Math.hypot(vx, vy);
        if (magnitude > speed && magnitude > 0) {
            vx *= speed / magnitude;
            vy *= speed / magnitude;
        }
        double omega = automatic || Math.abs(input.omega) < .05 ? turn : input.omega;
        var field = new Translation2d(vx, vy).rotateBy(pose.getRotation());
        var bounded = GeomUtil.limitVelocityTowardFieldEdge(field, pose.getTranslation(), point,
                settings.wallDistance, settings.wallSpeed).rotateBy(pose.getRotation().unaryMinus());
        Logger.recordOutput("Drive/AutoIntakeAssist/HasTarget", true);
        Logger.recordOutput("Drive/AutoIntakeAssist/Target", new Pose2d(point, pose.getRotation()));
        Logger.recordOutput("Drive/AutoIntakeAssist/Age", age);
        return new ChassisVelocities(bounded.getX(), bounded.getY(), omega);
    }

    private ChassisVelocities lost(ChassisVelocities input) {
        reset();
        return input;
    }
}
