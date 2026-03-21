package frc.robot.commands.Combined;

import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Spindexer.Spindexer;
import frc.robot.subsystems.Shooter.Turret.Turret;

public class ShootPreset extends Shoot {

    public ShootPreset(Flywheel flywheel,
                       Spindexer spindexer,
                       Turret turret) {

        super(flywheel, spindexer, turret,
              6700.0,
              67.0); //TODO tune
    }
}