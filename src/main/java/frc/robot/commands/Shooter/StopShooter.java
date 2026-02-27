package frc.robot.commands.Shooter;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.subsystems.Shooter.Flywheel.*;

public class StopShooter extends InstantCommand {

    public StopShooter(Flywheel flywheel) {
        super(flywheel::stop, flywheel);
    }
}