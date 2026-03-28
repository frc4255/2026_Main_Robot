package frc.robot.commands.Auto;

import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.Supervisor;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;


public class AutoShootSequence extends SequentialCommandGroup {

    public AutoShootSequence(Supervisor supervisor, Flywheel flywheel, double feedSeconds) {
        addCommands(
            new InstantCommand(() -> supervisor.setMode(Supervisor.Mode.SHOOTING), supervisor),
            new WaitUntilCommand(flywheel::isReady).withTimeout(2.0),
            new WaitCommand(feedSeconds),
            new InstantCommand(() -> supervisor.setMode(Supervisor.Mode.IDLE), supervisor)
        );
    }
}
