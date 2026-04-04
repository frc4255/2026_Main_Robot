package frc.robot.commands.Shooter;

import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import frc.robot.subsystems.Shooter.ShooterConstants;
import frc.robot.subsystems.Shooter.Turret.Turret;
import frc.robot.tuning.TuningManager;

/** Default command for the turret: auto-aims when a shot is requested, otherwise holds neutral. */
public class AutoAimTurret extends Command {
    private final Turret turret;
    private final RobotState robotState;
    private final Supplier<Rotation2d> headingSupplier;
    private final BooleanSupplier aimRequested;

    public AutoAimTurret(Turret turret, RobotState robotState, Supplier<Rotation2d> headingSupplier,
                         BooleanSupplier aimRequested) {
        this.turret = turret;
        this.robotState = robotState;
        this.headingSupplier = headingSupplier;
        this.aimRequested = aimRequested;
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

        if (aimRequested.getAsBoolean() || DriverStation.isAutonomous()) {
            RobotState.TurretControlOutput control =
                    robotState.calculateTurretControl(headingSupplier.get(), turret.getAngleRadians());
            turret.setGoalRadians(control.goalRobotRad(), 0.0);
        } else {
            turret.setGoalRadians(ShooterConstants.Turret.TURRET_NEUTRAL_POSITION_RAD);
        }
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
