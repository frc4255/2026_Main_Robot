package frc.robot.autos;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import edu.wpi.first.wpilibj2.command.*;
import frc.robot.Supervisor;
import frc.robot.Swerve.Swerve;
import frc.robot.commands.Auto.*;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;

public class Path4Red extends SequentialCommandGroup {

    public Path4Red(Swerve drive, Supervisor supervisor, Flywheel flywheel) {

        var p4  = Choreo.<SwerveSample>loadTrajectory("P4").get();
        var p4b = Choreo.<SwerveSample>loadTrajectory("P4b").get();
        var p4c = Choreo.<SwerveSample>loadTrajectory("P4c").get();
        var p4d = Choreo.<SwerveSample>loadTrajectory("P4d").get();
        var p4e = Choreo.<SwerveSample>loadTrajectory("P4e").get();
        var p4f = Choreo.<SwerveSample>loadTrajectory("P4f").get();
        var p4g = Choreo.<SwerveSample>loadTrajectory("P4g").get();

        addCommands(
            new WaitCommand(0.1),
            new InstantCommand(() -> p4.getInitialPose(true).ifPresent(drive::setPose)),
            new WaitCommand(0.5),

            AutoBuilder.followRed(p4, drive),

            new ParallelRaceGroup(
                AutoBuilder.followRed(p4b, drive),
                AutoBuilder.intake(supervisor)
            ),
            AutoBuilder.stopIntake(supervisor),

            AutoBuilder.followRed(p4c, drive),

            new ParallelRaceGroup(
                AutoBuilder.followRed(p4d, drive),
                AutoBuilder.shoot(supervisor, flywheel)
            ),

            AutoBuilder.followRed(p4e, drive),

            new ParallelRaceGroup(
                AutoBuilder.followRed(p4f, drive),
                AutoBuilder.intake(supervisor)
            ),
            AutoBuilder.stopIntake(supervisor),

            AutoBuilder.followRed(p4g, drive),
            AutoBuilder.shoot(supervisor, flywheel)
        );
    }
}
