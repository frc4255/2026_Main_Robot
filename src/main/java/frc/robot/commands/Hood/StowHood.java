package frc.robot.commands.Hood;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.subsystems.Shooter.VariableHood.VariableHood;

/** Stows the hood. */
public class StowHood extends InstantCommand {
    public StowHood(VariableHood hood) {
        super(hood::goToStowed, hood);
    }
}
