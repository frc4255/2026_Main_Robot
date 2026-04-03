package frc.robot.commands.Auto;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc.robot.Supervisor;
import frc.robot.Swerve.Swerve;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;

public class AutoShootSequence extends SequentialCommandGroup {

    public AutoShootSequence(Supervisor supervisor, Flywheel flywheel,
                              Swerve drive, double feedSeconds) {
        addCommands(
            new InstantCommand(() -> drive.drive(
                new Translation2d(0, 0), 0, true, false), drive),

            new InstantCommand(() -> supervisor.setMode(Supervisor.Mode.SHOOTING), supervisor),

            new WaitUntilCommand(flywheel::isReady).withTimeout(2.0),

            new WaitCommand(feedSeconds),

            new InstantCommand(() -> supervisor.setMode(Supervisor.Mode.IDLE), supervisor)
        );
    }
}
