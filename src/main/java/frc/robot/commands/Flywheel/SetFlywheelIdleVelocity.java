package frc.robot.commands.Flywheel;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;

/** Maintains an idle flywheel RPM while scheduled. */
public class SetFlywheelIdleVelocity extends Command {
    private final Flywheel flywheel;
    private final DoubleSupplier rpmSupplier;

    public SetFlywheelIdleVelocity(Flywheel flywheel, double idleRpm) {
        this(flywheel, () -> idleRpm);
    }

    public SetFlywheelIdleVelocity(Flywheel flywheel, DoubleSupplier rpmSupplier) {
        this.flywheel = flywheel;
        this.rpmSupplier = rpmSupplier;
        addRequirements(flywheel);
    }

    @Override
    public void initialize() {
        flywheel.start();
    }

    @Override
    public void execute() {
        flywheel.speedRequest(rpmSupplier.getAsDouble());
    }

    @Override
    public void end(boolean interrupted) {
        flywheel.Idle();
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}

