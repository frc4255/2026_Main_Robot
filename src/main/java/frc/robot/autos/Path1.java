package frc.robot.autos;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import edu.wpi.first.wpilibj2.command.*;
import frc.robot.Swerve.Swerve;
import frc.robot.commands.Auto.*;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Intake.*;
import frc.robot.Supervisor;

public class Path1 extends SequentialCommandGroup {

    public Path1(Swerve drive, Supervisor supervisor, Flywheel flywheel, Intake intake) {

        var p1  = Choreo.<SwerveSample>loadTrajectory("P1").get();
        var p1b = Choreo.<SwerveSample>loadTrajectory("P1b").get();
        var p1c = Choreo.<SwerveSample>loadTrajectory("P1c").get();
        var p1d = Choreo.<SwerveSample>loadTrajectory("P1d").get();
        var p1e = Choreo.<SwerveSample>loadTrajectory("P1e").get();
        var p1f = Choreo.<SwerveSample>loadTrajectory("P1f").get();
        var p1g = Choreo.<SwerveSample>loadTrajectory("P1g").get();

        addCommands(

            new InstantCommand(() -> supervisor.setMode(Supervisor.Mode.DONOTHING), supervisor),
            
            new WaitCommand(0.1),
            new InstantCommand(() -> p1.getInitialPose(false).ifPresent(drive::setPose)),
            new WaitCommand(0.5),

            AutoBuilder.shoot(supervisor, flywheel, drive),

            AutoBuilder.follow(p1, drive),

            new ParallelRaceGroup(
                AutoBuilder.follow(p1b, drive),
                AutoBuilder.intake(supervisor, intake)
            ),
            AutoBuilder.stopIntake(supervisor, intake),

            AutoBuilder.follow(p1c, drive),
            AutoBuilder.follow(p1d, drive),
            AutoBuilder.follow(p1e, drive),

            new ParallelDeadlineGroup(
                AutoBuilder.follow(p1f, drive),
                AutoBuilder.intake(supervisor, intake)
            ),
            AutoBuilder.stopIntake(supervisor, intake),

            AutoBuilder.follow(p1g, drive),

            AutoBuilder.shoot(supervisor, flywheel, drive)
        );
    }
}
