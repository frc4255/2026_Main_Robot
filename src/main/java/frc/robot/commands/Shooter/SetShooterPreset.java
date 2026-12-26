package frc.robot.commands.Shooter;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Shooter.Turret.Turret;

public class SetShooterPreset extends Command {

    private final Turret m_turret;
    private final double m_angle;

    public SetShooterPreset(Turret turret, double angle) {
        m_turret = turret;
        m_angle = angle;
        addRequirements(turret);
    }

    @Override
    public void initialize() {
        m_turret.setGoalDegrees(m_angle);
    }

    @Override
    public boolean isFinished() {
        return m_turret.atGoal();
    }
}