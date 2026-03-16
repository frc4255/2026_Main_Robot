package frc.robot.commands.Auto;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc.robot.Supervisor;
import frc.robot.commands.Supervisor.SetSupervisorMode;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Spindexer.Spindexer;

/**
 * Autonomous shooting helper: enter SHOOTING mode, wait until ready, then feed for a fixed
 * duration.
 */
public class AutoShootSequence extends SequentialCommandGroup {
    public AutoShootSequence(Supervisor supervisor, Flywheel flywheel, Spindexer spindexer, double feedSeconds) {
        super(
                new SetSupervisorMode(supervisor, Supervisor.Mode.SHOOTING),
                new WaitUntilCommand(flywheel::isReady),
                new WaitCommand(0.1), // brief settle time
                new InstantCommand(spindexer::runSpindexer, spindexer),
                new WaitCommand(feedSeconds),
                new InstantCommand(spindexer::stopSpindexer, spindexer),
                new SetSupervisorMode(supervisor, Supervisor.Mode.POST_SHOOT));
    }
}
