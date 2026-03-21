package frc.robot.commands.Turret;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.subsystems.Shooter.Turret.Turret;

/**
 * Zeros the turret encoder at the current physical position.
 *
 * <p>Bind this command to a button used during robot setup. The turret must be manually
 * positioned at its mechanical zero (forward-facing) before triggering this command.
 * The TalonFX integrated encoder is relative, so this defines the origin for all
 * subsequent auto-aim setpoints.
 */
public class ZeroTurretAtCurrentPosition extends InstantCommand {
    public ZeroTurretAtCurrentPosition(Turret turret) {
        super(turret::zeroAtCurrentPosition, turret);
    }
}
