package frc.robot.commands.Shooter;

import java.util.function.Supplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import frc.robot.subsystems.Shooter.Turret.Turret;
import frc.robot.tuning.TuningManager;

/** Default command to keep the turret pointed at the active target with velocity lead. */
public class AutoAimTurret extends Command {
    private final Turret turret;
    private final RobotState robotState;
    private final Supplier<Rotation2d> headingSupplier;
    private double lastTimestamp = Timer.getFPGATimestamp();
    private double lastHeadingRad = 0.0;

    public AutoAimTurret(Turret turret, RobotState robotState, Supplier<Rotation2d> headingSupplier) {
        this.turret = turret;
        this.robotState = robotState;
        this.headingSupplier = headingSupplier;
        addRequirements(turret);
    }

    @Override
    public void initialize() {
        lastTimestamp = Timer.getFPGATimestamp();
        lastHeadingRad = headingSupplier.get().getRadians();
        robotState.resetTurretGoal(turret.getAngleRadians(), headingSupplier.get());
    }

    @Override
    public void execute() {
        // Don't fight tuning mode — Turret.periodic() handles the goal when tuning is active.
        if (TuningManager.isTuningMode()) return;

        double now = Timer.getFPGATimestamp();
        double dt = now - lastTimestamp;
        if (dt <= 0.0 || dt > 0.25) {
            dt = 0.02;
        }
        lastTimestamp = now;

        double headingRad = headingSupplier.get().getRadians();
        double deltaHeading = MathUtil.inputModulus(headingRad - lastHeadingRad, -Math.PI, Math.PI);
        double robotAngularRate = deltaHeading / dt;
        lastHeadingRad = headingRad;

        RobotState.TurretControlOutput control = robotState.calculateTurretControl(
                headingSupplier.get(),
                robotAngularRate,
                turret.getAngleRadians(),
                turret.getVelocityRadPerSec(),
                dt);

        turret.setGoalRadians(control.goalRobotRad(), control.velocityFeedforwardRadPerSec());
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
