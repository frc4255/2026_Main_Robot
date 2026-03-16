package frc.robot.commands.Supervisor;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.Supervisor;

/** Programmatic state change helper for autonomous or scripting. */
public class SetSupervisorMode extends InstantCommand {
    public SetSupervisorMode(Supervisor supervisor, Supervisor.Mode mode) {
        super(() -> supervisor.setMode(mode), supervisor);
    }
}
