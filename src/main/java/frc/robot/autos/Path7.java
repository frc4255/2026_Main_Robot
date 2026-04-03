package frc.robot.autos;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import edu.wpi.first.wpilibj2.command.*;
import frc.robot.Swerve.Swerve;
import frc.robot.commands.Auto.*;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.Supervisor;

public class Path7 extends SequentialCommandGroup {

    public Path7(Swerve drive, Supervisor supervisor, Flywheel flywheel) {

        var p7  = Choreo.<SwerveSample>loadTrajectory("P7").get();
        var p7b = Choreo.<SwerveSample>loadTrajectory("P7b").get();
        var p7c = Choreo.<SwerveSample>loadTrajectory("P7c").get();

        addCommands(
            new WaitCommand(0.1),
            new InstantCommand(() -> p7.getInitialPose(false).ifPresent(drive::setPose)),
            new WaitCommand(0.5),

            // Cycle 1
            AutoBuilder.follow(p7, drive),

            new ParallelRaceGroup(
                AutoBuilder.follow(p7b, drive),
                AutoBuilder.intake(supervisor)
            ),
            AutoBuilder.stopIntake(supervisor),

            AutoBuilder.follow(p7c, drive),
            new WaitCommand(1),
            AutoBuilder.shoot(supervisor, flywheel),
            

            // Cycle 2
            new InstantCommand(() -> p7.getInitialPose(false).ifPresent(drive::setPose)),
            new WaitCommand(0.5),

            AutoBuilder.follow(p7, drive),

            new ParallelRaceGroup(
                AutoBuilder.follow(p7b, drive),
                AutoBuilder.intake(supervisor)
            ),
            AutoBuilder.stopIntake(supervisor),

            AutoBuilder.follow(p7c, drive),
            AutoBuilder.shoot(supervisor, flywheel)
        );
    }
}