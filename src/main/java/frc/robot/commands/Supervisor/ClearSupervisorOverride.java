package frc.robot.commands.Supervisor;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.Supervisor;

/** Clears manual supervisor override, returning control to trigger-based transitions. */
public class ClearSupervisorOverride extends InstantCommand {
    public ClearSupervisorOverride(Supervisor supervisor) {
        super(supervisor::clearOverride, supervisor);
    }
}
