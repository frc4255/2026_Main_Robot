package frc.robot.commands.Combined;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Shooter.Flywheel.*;
import frc.robot.subsystems.Spindexer.*;
import frc.robot.subsystems.Shooter.Pivot.*;

public class Shoot extends Command {

    private final Flywheel m_flywheel;
    private final Spindexer m_spindexer;
    private final Pivot m_pivot;

    private final double targetRPM;
    private final double targetAngle;

    private static final double RPM_TOLERANCE = 100.0;

    public Shoot(Flywheel flywheel, Spindexer spindexer, Pivot pivot, double targetRPM, double targetAngle) {

        m_flywheel = flywheel;
        m_spindexer = spindexer;
        m_pivot = pivot;
        this.targetRPM = targetRPM;
        this.targetAngle = targetAngle;

        addRequirements(flywheel, spindexer, pivot);
    }

    @Override
    public void initialize() {
        m_flywheel.shoot();
        m_pivot.setGoalDegrees(targetAngle);
    }

    @Override
    public void execute() {
        double currentRPM = m_flywheel.getFlywheelRadPerSec();

        if (Math.abs(currentRPM - targetRPM) <= RPM_TOLERANCE
                && m_pivot.atGoal()) {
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