package frc.robot.commands.Shooter;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Shooter.Flywheel.*;

public class SpinUpFlyWheel extends Command {
    private final Flywheel m_flywheel;
    private final double m_targetRPM;

    public SpinUpFlyWheel(Flywheel flywheel, double targetRPM) {
        m_flywheel = flywheel;
        m_targetRPM = targetRPM;
        addRequirements(flywheel);
    }

    @Override
    public void initialize() {
        m_flywheel.start();
        m_flywheel.speedRequest(m_targetRPM);
    }

    @Override
    public void end(boolean interrupted) {
        m_flywheel.stop();

    }

    @Override 
    public boolean isFinished() {
        return false;
    }
    

}
