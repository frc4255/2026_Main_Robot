package frc.robot.commands.Turret;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.subsystems.Shooter.Pivot.Pivot;

/** Seeds the turret encoder position from the absolute CANcoder reading. */
public class SeedTurretEncoderFromCANcoder extends InstantCommand {
    public SeedTurretEncoderFromCANcoder(Pivot pivot) {
        super(pivot::seedFromCANCoder, pivot);
    }
}
