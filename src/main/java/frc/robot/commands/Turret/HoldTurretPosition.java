package frc.robot.commands.Turret;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Shooter.Pivot.Pivot;

/** Holds the current turret position. */
public class HoldTurretPosition extends Command {
    private final Pivot pivot;
    private double holdPositionRad;

    public HoldTurretPosition(Pivot pivot) {
        this.pivot = pivot;
        addRequirements(pivot);
    }

    @Override
    public void initialize() {
        holdPositionRad = pivot.getAngleRadians();
    }

    @Override
    public void execute() {
        pivot.setGoalRadians(holdPositionRad);
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}

