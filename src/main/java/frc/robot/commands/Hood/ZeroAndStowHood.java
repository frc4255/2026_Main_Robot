package frc.robot.commands.Hood;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.subsystems.Shooter.VariableHood.VariableHood;

/** Drives hood into hard stop, zeros, and holds at stowed. */
public class ZeroAndStowHood extends InstantCommand {
    public ZeroAndStowHood(VariableHood hood) {
        super(hood::zeroAndStow, hood);
    }
}
