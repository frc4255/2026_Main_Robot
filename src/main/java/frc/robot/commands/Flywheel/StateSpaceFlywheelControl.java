package frc.robot.commands.Flywheel;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;

/**
 * Placeholder for state-space (LQR + Kalman) flywheel control. Currently drives the flywheel toward
 * the requested RPM using the subsystem interface; swap the internals with a state-space controller
 * when available.
 */
public class StateSpaceFlywheelControl extends Command {
    private final Flywheel flywheel;
    private final DoubleSupplier rpmSupplier;

    public StateSpaceFlywheelControl(Flywheel flywheel, double rpm) {
        this(flywheel, () -> rpm);
    }

    public StateSpaceFlywheelControl(Flywheel flywheel, DoubleSupplier rpmSupplier) {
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

