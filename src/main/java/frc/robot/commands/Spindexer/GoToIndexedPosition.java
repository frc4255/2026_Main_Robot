package frc.robot.commands.Spindexer;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Spindexer.Spindexer;

/** Moves the spindexer to a safe indexed position. */
public class GoToIndexedPosition extends Command {
    private final Spindexer spindexer;

    public GoToIndexedPosition(Spindexer spindexer) {
        this.spindexer = spindexer;
        addRequirements(spindexer);
    }

    @Override
    public void initialize() {
        spindexer.goToIndexedPosition();
    }

    @Override
    public boolean isFinished() {
        return spindexer.atIndexedPosition();
    }
}

