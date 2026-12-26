package frc.robot.commands.Spindexer;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Spindexer.Spindexer;

/** Runs the spindexer in reverse while scheduled. */
public class RunSpindexerReverse extends Command {
    private final Spindexer spindexer;

    public RunSpindexerReverse(Spindexer spindexer) {
        this.spindexer = spindexer;
        addRequirements(spindexer);
    }

    @Override
    public void execute() {
        spindexer.runSpindexerReverse();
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

