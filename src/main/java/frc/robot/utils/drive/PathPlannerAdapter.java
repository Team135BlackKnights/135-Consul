package frc.robot.utils.drive;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.FollowPathCommand;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.commands.PathfindingCommand;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathConstraints;
import frc.robot.RobotContainer;
import frc.robot.subsystems.drive.DrivetrainS;
import java.util.Set;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

// SystemCore alpha-4.1 exposes v2 commands. Only the v3 scheduler owns and ticks them.
public final class PathPlannerAdapter implements Command {
    private final org.wpilib.command2.Command vendor;
    private final Set<Mechanism> requirements;
    private boolean done;

    private PathPlannerAdapter(org.wpilib.command2.Command vendor, Mechanism... requirements) {
        this.vendor = vendor;
        this.requirements = Set.of(requirements);
    }

    @Override public String name() { return vendor.getName(); }
    @Override public Set<Mechanism> requirements() { return requirements; }

    @Override public void run(Coroutine c) {
        done = false;
        vendor.initialize();
        do {
            vendor.execute();
            if (vendor.isFinished()) {
                done = true;
                return;
            }
            c.yield();
        } while (true);
    }

    @Override public void onExit() { vendor.end(!done); }

    public static Command pathfind(DrivetrainS drive, Pose2d goal, PathConstraints constraints, double endVelocity) {
        return new PathPlannerAdapter(AutoBuilder.pathfindToPose(goal, constraints, endVelocity), drive);
    }

    public static Command auto(String file, DrivetrainS drive) {
        return new PathPlannerAdapter(new PathPlannerAuto(file), drive);
    }

    public static Command follow(Mechanism simulation, FollowPathCommand path) {
        return new PathPlannerAdapter(path, simulation);
    }

    public static Command warmup() {
        return Command.noRequirements(c -> {
            if (!RobotState.isDisabled()) return;
            c.await(new PathPlannerAdapter(FollowPathCommand.warmupCommand()));
            if (!RobotState.isDisabled()) return;
            c.await(new PathPlannerAdapter(new PathfindingCommand(
                    new Pose2d(15, 4, Rotation2d.k180deg), new PathConstraints(8, 11, 4, 4),
                    () -> new Pose2d(1.5, 4, Rotation2d.ZERO), ChassisVelocities::new,
                    (speeds, feedforwards) -> {},
                    new PPHolonomicDriveController(new PIDConstants(5, 0, 0), new PIDConstants(5, 0, 0)),
                    DriveConstants.mainConfig)));
            System.out.println("[PathPlanner] PathfindingCommand finished warmup");
        }).whenExited(() -> RobotContainer.field.getObject("target pose")
                .setPose(new Pose2d(-50, -50, Rotation2d.ZERO))).named("PathPlanner warmup");
    }
}
