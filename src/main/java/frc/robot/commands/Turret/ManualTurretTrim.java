package frc.robot.commands.Turret;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Shooter.Pivot.Pivot;

/** Small incremental offset for manual turret trim. */
public class ManualTurretTrim extends Command {
    private final Pivot pivot;
    private final DoubleSupplier trimInput;
    private final double stepRadians;
    private double goalRad;

    public ManualTurretTrim(Pivot pivot, DoubleSupplier trimInput, double stepRadians) {
        this.pivot = pivot;
        this.trimInput = trimInput;
        this.stepRadians = stepRadians;
        addRequirements(pivot);
    }

    @Override
    public void initialize() {
        goalRad = pivot.getAngleRadians();
    }

    @Override
    public void execute() {
        double input = trimInput.getAsDouble();
        if (Math.abs(input) > 1e-3) {
            goalRad += input * stepRadians;
        }
        pivot.setGoalRadians(goalRad);
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}

