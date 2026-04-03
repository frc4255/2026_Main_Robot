package frc.robot.autos;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import edu.wpi.first.wpilibj2.command.*;
import frc.robot.Swerve.Swerve;
import frc.robot.commands.Auto.*;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Intake.*;
import frc.robot.Supervisor;

public class Path6 extends SequentialCommandGroup {

    public Path6(Swerve drive, Supervisor supervisor, Flywheel flywheel, Intake intake) {

        var p6  = Choreo.<SwerveSample>loadTrajectory("P6").get();
        var p6b = Choreo.<SwerveSample>loadTrajectory("P6b").get();
        var p6c = Choreo.<SwerveSample>loadTrajectory("P6c").get();

        addCommands(
            new InstantCommand(() -> supervisor.setMode(Supervisor.Mode.DONOTHING), supervisor),
            new WaitCommand(0.1),
            new InstantCommand(() -> p6.getInitialPose(false).ifPresent(drive::setPose)),
            new WaitCommand(0.5),

            AutoBuilder.shoot(supervisor, flywheel, drive),

            AutoBuilder.follow(p6, drive),

            new ParallelDeadlineGroup(
                AutoBuilder.follow(p6b, drive),
                AutoBuilder.intake(supervisor, intake)
            ),
            AutoBuilder.stopIntake(supervisor, intake),

            AutoBuilder.follow(p6c, drive),

            AutoBuilder.shoot(supervisor, flywheel, drive)
        );
    }
}
