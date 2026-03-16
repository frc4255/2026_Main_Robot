package frc.robot.commands.Turret;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Shooter.Pivot.Pivot;

/** ProfiledPID to angle command for the turret pivot. */
public class SetTurretAngle extends Command {
    private final Pivot pivot;
    private final DoubleSupplier angleSupplierRad;

    public SetTurretAngle(Pivot pivot, double angleRadians) {
        this(pivot, () -> angleRadians);
    }

    public SetTurretAngle(Pivot pivot, DoubleSupplier angleSupplierRad) {
        this.pivot = pivot;
        this.angleSupplierRad = angleSupplierRad;
        addRequirements(pivot);
    }

    @Override
    public void execute() {
        pivot.setGoalRadians(angleSupplierRad.getAsDouble());
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}

