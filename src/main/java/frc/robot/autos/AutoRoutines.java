package frc.robot.autos;

import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;
import choreo.auto.AutoTrajectory;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Supervisor;
import frc.robot.Swerve.Swerve;
import frc.robot.commands.Auto.AutoShootSequence;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Spindexer.Spindexer;

/**
 * Houses all autonomous routines built on ChoreoLib's trigger-based auto system.
 *
 * <p>Each public method returns an {@link AutoRoutine} that can be added to the auto chooser
 * via {@code routine.cmd()}.
 *
 * <p>Trajectory names must match the filenames created in the Choreo GUI
 * (saved to {@code src/main/deploy/choreo/}).
 */
public class AutoRoutines {
    private final AutoFactory factory;
    private final AutoFactory rightFactory;
    private final Supervisor supervisor;
    private final Flywheel flywheel;
    private final Spindexer spindexer;

    /** Duration in seconds to feed the spindexer when shooting during side autos. */
    private static final double SIDE_SHOOT_SECONDS = 1.5;

    /** Duration in seconds to feed the spindexer when shooting 8 preloads from the hub. */
    private static final double PRELOAD_SHOOT_SECONDS = 4.0;

    /** Duration in seconds to feed the spindexer when shooting from the outpost or depot. */
    private static final double HUB_CYCLE_SHOOT_SECONDS = 1.5;

    public AutoRoutines(Swerve swerve, Supervisor supervisor, Flywheel flywheel, Spindexer spindexer) {
        this.supervisor = supervisor;
        this.flywheel = flywheel;
        this.spindexer = spindexer;

        this.factory = new AutoFactory(
            swerve::getPose,
            swerve::setPose,
            swerve::followTrajectory,
            false,  // no alliance flipping — separate left/right paths
            swerve
        );

        this.rightFactory = new AutoFactory(
            swerve::getPose,
            swerve::setPose,
            swerve::followTrajectory,
            true,   // flip left-side paths when on Red alliance → produces right-side paths
            swerve
        );
    }

    public AutoRoutine rightSideDefault() {
        return makeTwoCycleAuto("RightSideDefault", "LeftSide", rightFactory);
    }

    public AutoRoutine leftSideDefault() {
        return makeTwoCycleAuto("LeftSideDefault", "LeftSide", factory);
    }

    /**
     * Two-cycle side auto: intake is always deployed. Each cycle follows a continuous path
     * (trench → center → alliance zone) while intaking, then shoots at the end.
     *
     * <p>Expected Choreo trajectories:
     * <ul>
     *   <li>{@code prefix_Cycle1} — first full path (trench → center → alliance zone)
     *   <li>{@code prefix_Cycle2} — second path (slightly different route, same pattern)
     * </ul>
     */
    private AutoRoutine makeTwoCycleAuto(String routineName, String prefix, AutoFactory f) {
        AutoRoutine routine = f.newRoutine(routineName);

        AutoTrajectory cycle1 = routine.trajectory(prefix + "_Cycle1");
        AutoTrajectory cycle2 = routine.trajectory(prefix + "_Cycle2");

        // --- Routine start: deploy intake, reset odometry, follow first path ---
        routine.active().onTrue(
            Commands.sequence(
                Commands.runOnce(() -> supervisor.setMode(Supervisor.Mode.INTAKING)),
                cycle1.resetOdometry(),
                cycle1.cmd()
            )
        );

        // Cycle 1 done → shoot, then start cycle 2
        cycle1.done().onTrue(
            Commands.sequence(
                new AutoShootSequence(supervisor, flywheel, spindexer, SIDE_SHOOT_SECONDS),
                Commands.runOnce(() -> supervisor.setMode(Supervisor.Mode.INTAKING)),
                cycle2.cmd()
            )
        );

        // Cycle 2 done → shoot, then restore teleop control
        cycle2.done().onTrue(
            Commands.sequence(
                new AutoShootSequence(supervisor, flywheel, spindexer, SIDE_SHOOT_SECONDS),
                Commands.runOnce(supervisor::clearOverride)
            )
        );

        return routine;
    }

    /**
     * Hub-start auto: shoot 8 preloads from directly in front of the hub, then path to outpost
     * (intaking), shoot, return to hub area (intaking), shoot.
     *
     * <p>Expected Choreo trajectories:
     * <ul>
     *   <li>{@code Hub_ToOutpost} — hub area → outpost
     *   <li>{@code Outpost_ToHub} — outpost → hub area
     * </ul>
     */
    public AutoRoutine hubAuto() {
        AutoRoutine routine = factory.newRoutine("HubAuto");

        AutoTrajectory toOutpost = routine.trajectory("Hub_ToOutpost");
        AutoTrajectory toHub     = routine.trajectory("Outpost_ToHub");

        // --- Routine start: shoot preloads, then start driving to outpost ---
        routine.active().onTrue(
            Commands.sequence(
                toOutpost.resetOdometry(),
                new AutoShootSequence(supervisor, flywheel, spindexer, PRELOAD_SHOOT_SECONDS),
                Commands.runOnce(() -> supervisor.setMode(Supervisor.Mode.INTAKING)),
                toOutpost.cmd()
            )
        );

        // Arrived at outpost → shoot, then drive back to hub area
        toOutpost.done().onTrue(
            Commands.sequence(
                new AutoShootSequence(supervisor, flywheel, spindexer, HUB_CYCLE_SHOOT_SECONDS),
                Commands.runOnce(() -> supervisor.setMode(Supervisor.Mode.INTAKING)),
                toHub.cmd()
            )
        );

        // Arrived back at hub → shoot, then restore teleop control
        toHub.done().onTrue(
            Commands.sequence(
                new AutoShootSequence(supervisor, flywheel, spindexer, HUB_CYCLE_SHOOT_SECONDS),
                Commands.runOnce(supervisor::clearOverride)
            )
        );

        return routine;
    }
}
