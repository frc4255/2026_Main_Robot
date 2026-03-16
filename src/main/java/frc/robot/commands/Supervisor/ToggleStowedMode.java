package frc.robot.commands.Supervisor;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.Supervisor;

/** Toggles between STOWED and IDLE using manual override. */
public class ToggleStowedMode extends InstantCommand {
    public ToggleStowedMode(Supervisor supervisor) {
        super(() -> {
            if (supervisor.getMode() == Supervisor.Mode.STOWED) {
                supervisor.setMode(Supervisor.Mode.IDLE);
            } else {
                supervisor.setMode(Supervisor.Mode.STOWED);
            }
        }, supervisor);
    }
}
