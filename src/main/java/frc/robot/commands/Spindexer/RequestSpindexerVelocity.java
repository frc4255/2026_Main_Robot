package frc.robot.commands.Spindexer;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Spindexer.Spindexer;

/** Requests a spindexer velocity while held, then returns to zero on release. */
public class RequestSpindexerVelocity extends Command {
    private final Spindexer spindexer;
    private final double velocityRotPerSec;

    public RequestSpindexerVelocity(Spindexer spindexer, double velocityRotPerSec) {
        this.spindexer = spindexer;
        this.velocityRotPerSec = velocityRotPerSec;
        addRequirements(spindexer);
    }

    @Override
    public void initialize() {
        spindexer.setSpindexerVelocityRotPerSec(velocityRotPerSec);
    }

    @Override
    public void execute() {
        spindexer.setSpindexerVelocityRotPerSec(velocityRotPerSec);
    }

    @Override
    public void end(boolean interrupted) {
        spindexer.setSpindexerVelocityRotPerSec(0.0);
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
