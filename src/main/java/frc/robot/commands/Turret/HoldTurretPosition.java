package frc.robot.commands.Turret;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Shooter.Turret.Turret;

/** Holds the current turret position. */
public class HoldTurretPosition extends Command {
    private final Turret turret;
    private double holdPositionRad;

    public HoldTurretPosition(Turret turret) {
        this.turret = turret;
        addRequirements(turret);
    }

    @Override
    public void initialize() {
        holdPositionRad = turret.getAngleRadians();
    }

    @Override
    public void execute() {
        turret.setGoalRadians(holdPositionRad);
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}

