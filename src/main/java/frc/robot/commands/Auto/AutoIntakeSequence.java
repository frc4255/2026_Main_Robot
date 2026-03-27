package frc.robot.commands.Auto;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.subsystems.Intake.Intake;
import frc.robot.subsystems.Spindexer.Spindexer;

// Starts intake — runs until interrupted (used inside ParallelRaceGroup with follow())
public class AutoIntakeSequence extends InstantCommand {

    public AutoIntakeSequence(Intake intake, Spindexer spindexer) {
        super(() -> {
            intake.extendFull();
            intake.intakeFuel();
        }, intake);
    }
}