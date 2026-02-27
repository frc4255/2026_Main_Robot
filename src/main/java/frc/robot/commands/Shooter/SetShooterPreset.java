package frc.robot.commands.Shooter;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Shooter.Pivot.*;

public class SetShooterPreset extends Command {

    private final Pivot m_pivot;
    private final double m_angle;

    public SetShooterPreset(Pivot pivot, double angle) {
        m_pivot = pivot;
        m_angle = angle;
        addRequirements(pivot);
    }

    @Override
    public void initialize() {
        m_pivot.setGoalDegrees(m_angle);
    }

    @Override
    public boolean isFinished() {
        return m_pivot.atGoal();
    }
}