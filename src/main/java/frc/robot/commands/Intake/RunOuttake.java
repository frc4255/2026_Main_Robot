package frc.robot.commands.Intake;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Intake.*;
import frc.robot.subsystems.Spindexer.*;

public class RunOuttake extends Command {
    
    private final Intake m_intake;
    private final Spindexer m_spindexer;

    public RunOuttake(Intake intake, Spindexer spindexer) {
        m_intake = intake;
        m_spindexer = spindexer;
        addRequirements(intake, spindexer);
    }

    @Override
    public void initialize() {
        m_intake.outtakeFuel();
        m_spindexer.runSpindexerReverse();
    }

    @Override
    public void end(boolean interrupted) {
        m_intake.stopRoller();
        m_spindexer.stopSpindexer();

    }

    @Override
    public boolean isFinished() {
        return false;
    }

}