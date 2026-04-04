package frc.robot.autos;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import edu.wpi.first.wpilibj2.command.*;
import frc.robot.Swerve.Swerve;
import frc.robot.commands.Auto.*;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Intake.*;
import frc.robot.Supervisor;

public class Path5 extends SequentialCommandGroup {

    public Path5(Swerve drive, Supervisor supervisor, Flywheel flywheel, Intake intake) {

        var p5  = Choreo.<SwerveSample>loadTrajectory("P5").get();
        var p5b = Choreo.<SwerveSample>loadTrajectory("P5b").get();
        var p5c = Choreo.<SwerveSample>loadTrajectory("P5c").get();

        addCommands(
            new InstantCommand(() -> supervisor.setMode(Supervisor.Mode.DONOTHING), supervisor),
            new WaitCommand(0.1),
            new InstantCommand(() -> p5.getInitialPose(false).ifPresent(drive::setPose)),
            new WaitCommand(0.5),

            // Cycle 1
            AutoBuilder.follow(p5, drive),

            new ParallelDeadlineGroup(
                AutoBuilder.follow(p5b, drive),
                AutoBuilder.intake(supervisor, intake)
            ),
            AutoBuilder.stopIntake(supervisor, intake),

            AutoBuilder.follow(p5c, drive),
            AutoBuilder.shoot(supervisor, flywheel, drive),

            // Cycle 2
            new InstantCommand(() -> drive.resetAutoControllers()),
            new InstantCommand(() -> p5.getInitialPose(false).ifPresent(drive::setPose)),
            new WaitCommand(0.1),

            AutoBuilder.follow(p5, drive),

            new ParallelDeadlineGroup(
                AutoBuilder.follow(p5b, drive),
                AutoBuilder.intake(supervisor, intake)
            ),
            AutoBuilder.stopIntake(supervisor, intake),

            AutoBuilder.follow(p5c, drive),
            AutoBuilder.shoot(supervisor, flywheel, drive)
        );
    }
}
