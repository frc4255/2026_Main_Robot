package frc.robot.autos;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import edu.wpi.first.wpilibj2.command.*;
import frc.robot.Supervisor;
import frc.robot.Swerve.Swerve;
import frc.robot.commands.Auto.*;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Intake.*;

public class Path5Red extends SequentialCommandGroup {

    public Path5Red(Swerve drive, Supervisor supervisor, Flywheel flywheel, Intake intake) {

        var p5  = Choreo.<SwerveSample>loadTrajectory("P5").get();
        var p5b = Choreo.<SwerveSample>loadTrajectory("P5b").get();
        var p5c = Choreo.<SwerveSample>loadTrajectory("P5c").get();

        addCommands(
            new InstantCommand(() -> supervisor.setMode(Supervisor.Mode.DONOTHING), supervisor),
            new WaitCommand(0.1),
            new InstantCommand(() -> p5.getInitialPose(true).ifPresent(drive::setPose)),
            new WaitCommand(0.5),

            AutoBuilder.followRed(p5, drive),

            new ParallelDeadlineGroup(
                AutoBuilder.followRed(p5b, drive),
                AutoBuilder.intake(supervisor, intake)
            ),
            AutoBuilder.stopIntake(supervisor, intake),

            AutoBuilder.followRed(p5c, drive),
            AutoBuilder.shoot(supervisor, flywheel, drive),

            new InstantCommand(() -> drive.resetAutoControllers()),
            new InstantCommand(() -> p5.getInitialPose(false).ifPresent(drive::setPose)),
            new WaitCommand(0.1),

            AutoBuilder.followRed(p5, drive),

            new ParallelDeadlineGroup(
                AutoBuilder.followRed(p5b, drive),
                AutoBuilder.intake(supervisor, intake)
            ),
            AutoBuilder.stopIntake(supervisor, intake),

            AutoBuilder.followRed(p5c, drive),
            AutoBuilder.shoot(supervisor, flywheel, drive)
        );
    }
}
