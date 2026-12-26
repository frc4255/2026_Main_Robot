package frc.robot.commands.Turret;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Shooter.Turret.Turret;

/** Small incremental offset for manual turret trim. */
public class ManualTurretTrim extends Command {
    private final Turret turret;
    private final DoubleSupplier trimInput;
    private final double stepRadians;
    private double goalRad;

    public ManualTurretTrim(Turret turret, DoubleSupplier trimInput, double stepRadians) {
        this.turret = turret;
        this.trimInput = trimInput;
        this.stepRadians = stepRadians;
        addRequirements(turret);
    }

    @Override
    public void initialize() {
        goalRad = turret.getAngleRadians();
    }

    @Override
    public void execute() {
        double input = trimInput.getAsDouble();
        if (Math.abs(input) > 1e-3) {
            goalRad += input * stepRadians;
        }
        turret.setGoalRadians(goalRad);
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}

