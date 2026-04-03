package frc.robot.autos;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import edu.wpi.first.wpilibj2.command.*;
import frc.robot.Supervisor;
import frc.robot.Swerve.Swerve;
import frc.robot.commands.Auto.*;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;

public class Path6Red extends SequentialCommandGroup {

    public Path6Red(Swerve drive, Supervisor supervisor, Flywheel flywheel) {

        var p6  = Choreo.<SwerveSample>loadTrajectory("P6").get();
        var p6b = Choreo.<SwerveSample>loadTrajectory("P6b").get();
        var p6c = Choreo.<SwerveSample>loadTrajectory("P6c").get();

        addCommands(
            new WaitCommand(0.1),
            new InstantCommand(() -> p6.getInitialPose(true).ifPresent(drive::setPose)),
            new WaitCommand(0.5),

            AutoBuilder.shoot(supervisor, flywheel),
            AutoBuilder.followRed(p6, drive),

            new ParallelRaceGroup(
                AutoBuilder.followRed(p6b, drive),
                AutoBuilder.intake(supervisor)
            ),
            AutoBuilder.stopIntake(supervisor),

            AutoBuilder.followRed(p6c, drive),
            AutoBuilder.shoot(supervisor, flywheel)
        );
    }
}
