package frc.robot.commands.Combined;

import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Spindexer.Spindexer;
import frc.robot.subsystems.Shooter.Pivot.Pivot;

public class ShootPreset extends Shoot {

    public ShootPreset(Flywheel flywheel,
                       Spindexer spindexer,
                       Pivot pivot) {

        super(flywheel, spindexer, pivot,
              6700.0,
              67.0); //TODO tune
    }
}