package frc.robot.autos;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import edu.wpi.first.wpilibj2.command.*;
import frc.robot.Supervisor;
import frc.robot.Swerve.Swerve;
import frc.robot.commands.Auto.*;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;

public class Path3Red extends SequentialCommandGroup {

    public Path3Red(Swerve drive, Supervisor supervisor, Flywheel flywheel) {

        var p3  = Choreo.<SwerveSample>loadTrajectory("P3").get();
        var p3b = Choreo.<SwerveSample>loadTrajectory("P3b").get();
        var p3c = Choreo.<SwerveSample>loadTrajectory("P3c").get();

        addCommands(
            new WaitCommand(0.1),
            new InstantCommand(() -> p3.getInitialPose(true).ifPresent(drive::setPose)),
            new WaitCommand(0.5),

            AutoBuilder.shoot(supervisor, flywheel),
            AutoBuilder.followRed(p3, drive),

            new ParallelRaceGroup(
                AutoBuilder.followRed(p3b, drive),
                AutoBuilder.intake(supervisor)
            ),
            AutoBuilder.stopIntake(supervisor),

            AutoBuilder.followRed(p3c, drive),
            AutoBuilder.shoot(supervisor, flywheel)
        );
    }
}
