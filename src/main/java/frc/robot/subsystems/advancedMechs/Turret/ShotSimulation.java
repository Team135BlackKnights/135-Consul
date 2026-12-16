package frc.robot.subsystems.advancedMechs.Turret;

import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.*;
import org.wpilib.math.kinematics.ChassisVelocities;
import frc.robot.utils.maths.TimeUtil;

public final class ShotSimulation {
    private final String path;
    private final double releaseHeight, targetHeight;
    private double launchTime, duration, vertical;
    private Translation2d origin, velocity;
    private boolean feeding;

    public ShotSimulation(String name, double releaseHeight, double targetHeight) {
        this.path = name + "/Sim/Projectile";
        this.releaseHeight = releaseHeight;
        this.targetHeight = targetHeight;
    }

    public void update(boolean feed, Pose2d robot, Transform2d mount, ChassisVelocities chassis,
            double yaw, ShotCalculator.Solution shot) {
        double now = TimeUtil.getLogTimeSeconds();
        if (feed && !feeding && shot != null && shot.flightTime() > 0) {
            var launcher = robot.transformBy(mount);
            origin = launcher.getTranslation();
            launchTime = now;
            duration = shot.flightTime();
            var offset = mount.getTranslation();
            var inherited = new Translation2d(chassis.vx - chassis.omega * offset.getY(),
                    chassis.vy + chassis.omega * offset.getX()).rotateBy(robot.getRotation());
            velocity = new Translation2d(shot.distance() / duration,
                    launcher.getRotation().plus(Rotation2d.fromRadians(yaw))).plus(inherited);
            vertical = (targetHeight - releaseHeight) / duration + 4.905 * duration;
        }
        feeding = feed;
        if (origin == null) return;
        double elapsed = now - launchTime;
        if (elapsed < 0 || elapsed > duration) {
            origin = null;
            Logger.recordOutput(path, new Pose3d[0]);
            return;
        }
        var xy = origin.plus(velocity.times(elapsed));
        Logger.recordOutput(path, new Pose3d[] { new Pose3d(xy.getX(), xy.getY(),
                releaseHeight + vertical * elapsed - 4.905 * elapsed * elapsed, Rotation3d.ZERO) });
    }
}
