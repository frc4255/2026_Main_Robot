package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Spindexer.Spindexer;

public class FeedShooter extends Command {

    private final Spindexer m_spindexer;

    public FeedShooter(Spindexer spindexer) {
        m_spindexer = spindexer;
        addRequirements(spindexer);
    }

    @Override
    public void initialize() {
        m_spindexer.runSpindexer();
    }

    @Override
    public void end(boolean interrupted) {
        m_spindexer.stopSpindexer();
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}