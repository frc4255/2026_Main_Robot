package frc.robot.commands.Flywheel;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;

/** Disables control and allows passive slowdown. */
public class CoastDownFlywheel extends InstantCommand {
    public CoastDownFlywheel(Flywheel flywheel) {
        super(flywheel::coastDown, flywheel);
    }
}
