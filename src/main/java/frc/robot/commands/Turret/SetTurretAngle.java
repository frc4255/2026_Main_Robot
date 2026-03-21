package frc.robot.commands.Turret;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Shooter.Turret.Turret;

/** PID to angle command for the turret pivot. */
public class SetTurretAngle extends Command {
    private final Turret turret;
    private final DoubleSupplier angleSupplierRad;

    public SetTurretAngle(Turret turret, double angleRadians) {
        this(turret, () -> angleRadians);
    }

    public SetTurretAngle(Turret turret, DoubleSupplier angleSupplierRad) {
        this.turret = turret;
        this.angleSupplierRad = angleSupplierRad;
        addRequirements(turret);
    }

    @Override
    public void execute() {
        turret.setGoalRadians(angleSupplierRad.getAsDouble());
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}

