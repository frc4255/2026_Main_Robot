package frc.robot.commands.Shooter;

import java.util.function.Supplier;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import frc.robot.subsystems.Shooter.Turret.Turret;
import frc.robot.tuning.TuningManager;

/** Default command to keep the turret pointed at the active target. */
public class AutoAimTurret extends Command {
    private final Turret turret;
    private final RobotState robotState;
    private final Supplier<Rotation2d> headingSupplier;

    public AutoAimTurret(Turret turret, RobotState robotState, Supplier<Rotation2d> headingSupplier) {
        this.turret = turret;
        this.robotState = robotState;
        this.headingSupplier = headingSupplier;
        addRequirements(turret);
    }

    @Override
    public void initialize() {
        robotState.resetTurretGoal(turret.getAngleRadians(), headingSupplier.get());
    }

    @Override
    public void execute() {
        // Do not fight tuning mode; Turret.periodic() handles the goal when tuning is active.
        if (TuningManager.isTuningMode()) return;

        RobotState.TurretControlOutput control =
                robotState.calculateTurretControl(headingSupplier.get(), turret.getAngleRadians());

        turret.setGoalRadians(control.goalRobotRad());
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
