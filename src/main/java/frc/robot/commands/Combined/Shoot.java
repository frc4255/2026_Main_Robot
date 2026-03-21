package frc.robot.commands.Combined;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Shooter.Flywheel.*;
import frc.robot.subsystems.Spindexer.*;
import frc.robot.subsystems.Shooter.Turret.Turret;

public class Shoot extends Command {

    private final Flywheel m_flywheel;
    private final Spindexer m_spindexer;
    private final Turret m_turret;

    private final double targetRPM;
    private final double targetAngle;

    private static final double RPM_TOLERANCE = 100.0;

    public Shoot(Flywheel flywheel, Spindexer spindexer, Turret turret, double targetRPM, double targetAngle) {

        m_flywheel = flywheel;
        m_spindexer = spindexer;
        m_turret = turret;
        this.targetRPM = targetRPM;
        this.targetAngle = targetAngle;

        addRequirements(flywheel, spindexer, turret);
    }

    @Override
    public void initialize() {
        m_flywheel.shoot();
        m_turret.setGoalDegrees(targetAngle);
    }

    @Override
    public void execute() {
        double currentRPM = m_flywheel.getFlywheelRadPerSec();

        if (Math.abs(currentRPM - targetRPM) <= RPM_TOLERANCE
                && m_turret.atGoal()) {
            m_spindexer.runSpindexer();
        } else {
            m_spindexer.stopSpindexer();
        }
    }

    @Override
    public void end(boolean interrupted) {
        m_spindexer.stopSpindexer();
        m_flywheel.idle();
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}