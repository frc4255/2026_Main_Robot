package frc.robot.autos;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import edu.wpi.first.wpilibj2.command.*;
import frc.robot.Swerve.Swerve;
import frc.robot.commands.Auto.*;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Intake.*;
import frc.robot.Supervisor;

public class Path3 extends SequentialCommandGroup {

    public Path3(Swerve drive, Supervisor supervisor, Flywheel flywheel, Intake intake) {

        var p3  = Choreo.<SwerveSample>loadTrajectory("P3").get();
        var p3b = Choreo.<SwerveSample>loadTrajectory("P3b").get();
        var p3c = Choreo.<SwerveSample>loadTrajectory("P3c").get();

        addCommands(
            new InstantCommand(() -> supervisor.setMode(Supervisor.Mode.DONOTHING), supervisor),
            new WaitCommand(0.1),
            new InstantCommand(() -> p3.getInitialPose(false).ifPresent(drive::setPose)),
            new WaitCommand(0.5),

            AutoBuilder.shoot(supervisor, flywheel, drive),

            AutoBuilder.follow(p3, drive),

            new ParallelDeadlineGroup(
                AutoBuilder.follow(p3b, drive),
                AutoBuilder.intake(supervisor, intake)
            ),
            AutoBuilder.stopIntake(supervisor, intake),

            AutoBuilder.follow(p3c, drive),

            AutoBuilder.shoot(supervisor, flywheel, drive)
        );
    }
}
