package frc.robot.commands.Spindexer;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.subsystems.Spindexer.Spindexer;

/** Stops the spindexer and roller. */
public class StopSpindexer extends InstantCommand {
    public StopSpindexer(Spindexer spindexer) {
        super(spindexer::stopSpindexer, spindexer);
    }
}
