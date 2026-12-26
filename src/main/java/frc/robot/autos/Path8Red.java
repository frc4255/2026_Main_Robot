package frc.robot.autos;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import edu.wpi.first.wpilibj2.command.*;
import frc.robot.Swerve.Swerve;
import frc.robot.commands.Auto.*;

public class Path8Red extends SequentialCommandGroup {

    public Path8Red(Swerve drive) {

        var p8  = Choreo.<SwerveSample>loadTrajectory("P8").get();

        addCommands(
        
            new InstantCommand(() -> p8.getInitialPose(true).ifPresent(drive::setPose)),
            new WaitCommand(0.5),

            AutoBuilder.followRed(p8, drive)
        );

    }
}