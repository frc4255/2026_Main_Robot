package frc.robot.commands.Flywheel;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;

/** Stops the flywheel. */
public class StopFlywheel extends InstantCommand {
    public StopFlywheel(Flywheel flywheel) {
        super(flywheel::stop, flywheel);
    }
}
