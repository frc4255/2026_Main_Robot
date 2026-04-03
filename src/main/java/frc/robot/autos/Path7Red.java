package frc.robot.autos;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import edu.wpi.first.wpilibj2.command.*;
import frc.robot.Supervisor;
import frc.robot.Swerve.Swerve;
import frc.robot.commands.Auto.*;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;

public class Path7Red extends SequentialCommandGroup {

    public Path7Red(Swerve drive, Supervisor supervisor, Flywheel flywheel) {

        var p7  = Choreo.<SwerveSample>loadTrajectory("P7").get();
        var p7b = Choreo.<SwerveSample>loadTrajectory("P7b").get();
        var p7c = Choreo.<SwerveSample>loadTrajectory("P7c").get();

        addCommands(
            new WaitCommand(0.1),
            new InstantCommand(() -> p7.getInitialPose(true).ifPresent(drive::setPose)),
            new WaitCommand(0.5),

            AutoBuilder.followRed(p7, drive),

            new ParallelRaceGroup(
                AutoBuilder.followRed(p7b, drive),
                AutoBuilder.intake(supervisor)
            ),
            AutoBuilder.stopIntake(supervisor),

            AutoBuilder.followRed(p7c, drive),
            AutoBuilder.shoot(supervisor, flywheel),

            new InstantCommand(() -> p7.getInitialPose(true).ifPresent(drive::setPose)),
            new WaitCommand(0.5),

            AutoBuilder.followRed(p7, drive),

            new ParallelRaceGroup(
                AutoBuilder.followRed(p7b, drive),
                AutoBuilder.intake(supervisor)
            ),
            AutoBuilder.stopIntake(supervisor),

            AutoBuilder.followRed(p7c, drive),
            AutoBuilder.shoot(supervisor, flywheel)
        );
    }
}
