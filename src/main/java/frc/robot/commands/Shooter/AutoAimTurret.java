package frc.robot.commands.Shooter;

import java.util.function.Supplier;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import frc.robot.subsystems.Shooter.Pivot.Pivot;

/** Default command to keep the turret pointed at the active target with velocity lead. */
public class AutoAimTurret extends Command {
    private final Pivot pivot;
    private final RobotState robotState;
    private final Supplier<Rotation2d> headingSupplier;

    public AutoAimTurret(Pivot pivot, RobotState robotState, Supplier<Rotation2d> headingSupplier) {
        this.pivot = pivot;
        this.robotState = robotState;
        this.headingSupplier = headingSupplier;
        addRequirements(pivot);
    }

    @Override
    public void execute() {
        var turretYawRobotFrame = robotState.getTurretRobotRelativeSetpoint(
                headingSupplier.get(), pivot.getAngleRadians());
        pivot.setGoalRadians(turretYawRobotFrame.getRadians());
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
