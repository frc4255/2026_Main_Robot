package frc.robot.autos;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import edu.wpi.first.wpilibj2.command.*;
import frc.robot.Supervisor;
import frc.robot.Swerve.Swerve;
import frc.robot.commands.Auto.*;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;

public class Path2Red extends SequentialCommandGroup {

    public Path2Red(Swerve drive, Supervisor supervisor, Flywheel flywheel) {

        var p2  = Choreo.<SwerveSample>loadTrajectory("P2").get();
        var p2b = Choreo.<SwerveSample>loadTrajectory("P2b").get();
        var p2c = Choreo.<SwerveSample>loadTrajectory("P2c").get();
        var p2d = Choreo.<SwerveSample>loadTrajectory("P2d").get();

        addCommands(
            new WaitCommand(0.5),
            new InstantCommand(() -> p2.getInitialPose(true).ifPresent(drive::setPose)),
            new WaitCommand(0.1),

            AutoBuilder.followRed(p2, drive),

            new ParallelRaceGroup(
                AutoBuilder.followRed(p2b, drive),
                AutoBuilder.intake(supervisor)
            ),
            AutoBuilder.stopIntake(supervisor),

            AutoBuilder.followRed(p2c, drive),

            new ParallelRaceGroup(
                AutoBuilder.followRed(p2d, drive),
                AutoBuilder.shoot(supervisor, flywheel)
            ),

            new InstantCommand(() -> p2.getInitialPose(true).ifPresent(drive::setPose)),
            new WaitCommand(0.1),

            AutoBuilder.followRed(p2, drive),

            new ParallelRaceGroup(
                AutoBuilder.followRed(p2b, drive),
                AutoBuilder.intake(supervisor)
            ),
            AutoBuilder.stopIntake(supervisor),

            AutoBuilder.followRed(p2c, drive),

            new ParallelRaceGroup(
                AutoBuilder.followRed(p2d, drive),
                AutoBuilder.shoot(supervisor, flywheel)
            )
        );
    }
}
