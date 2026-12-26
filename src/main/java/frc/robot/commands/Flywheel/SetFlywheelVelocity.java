package frc.robot.commands.Flywheel;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;

/** Sets the flywheel to a requested RPM while scheduled. */
public class SetFlywheelVelocity extends Command {
    private final Flywheel flywheel;
    private final DoubleSupplier rpmSupplier;

    public SetFlywheelVelocity(Flywheel flywheel, double rpm) {
        this(flywheel, () -> rpm);
    }

    public SetFlywheelVelocity(Flywheel flywheel, DoubleSupplier rpmSupplier) {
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

