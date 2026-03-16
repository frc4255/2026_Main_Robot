package frc.robot.commands.Spindexer;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Spindexer.Spindexer;

/** Runs the spindexer forward and roller while scheduled. */
public class RunSpindexerForward extends Command {
    private final Spindexer spindexer;

    public RunSpindexerForward(Spindexer spindexer) {
        this.spindexer = spindexer;
        addRequirements(spindexer);
    }

    @Override
    public void execute() {
        spindexer.runSpindexer();
    }

    @Override
    public void end(boolean interrupted) {
        spindexer.stopSpindexer();
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}

