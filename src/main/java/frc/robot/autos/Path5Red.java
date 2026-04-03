package frc.robot.autos;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import edu.wpi.first.wpilibj2.command.*;
import frc.robot.Supervisor;
import frc.robot.Swerve.Swerve;
import frc.robot.commands.Auto.*;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;

public class Path5Red extends SequentialCommandGroup {

    public Path5Red(Swerve drive, Supervisor supervisor, Flywheel flywheel) {

        var p5  = Choreo.<SwerveSample>loadTrajectory("P5").get();
        var p5b = Choreo.<SwerveSample>loadTrajectory("P5b").get();
        var p5c = Choreo.<SwerveSample>loadTrajectory("P5c").get();

        addCommands(
            new WaitCommand(0.1),
            new InstantCommand(() -> p5.getInitialPose(true).ifPresent(drive::setPose)),
            new WaitCommand(0.5),

            AutoBuilder.followRed(p5, drive),

            new ParallelRaceGroup(
                AutoBuilder.followRed(p5b, drive),
                AutoBuilder.intake(supervisor)
            ),
            AutoBuilder.stopIntake(supervisor),

            AutoBuilder.followRed(p5c, drive),
            AutoBuilder.shoot(supervisor, flywheel),

            new InstantCommand(() -> p5.getInitialPose(true).ifPresent(drive::setPose)),
            new WaitCommand(0.5),

            AutoBuilder.followRed(p5, drive),

            new ParallelRaceGroup(
                AutoBuilder.followRed(p5b, drive),
                AutoBuilder.intake(supervisor)
            ),
            AutoBuilder.stopIntake(supervisor),

            AutoBuilder.followRed(p5c, drive),
            AutoBuilder.shoot(supervisor, flywheel)
        );
    }
}
