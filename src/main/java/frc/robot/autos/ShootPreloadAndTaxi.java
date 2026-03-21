package frc.robot.autos;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.Supervisor;
import frc.robot.Swerve.Swerve;
import frc.robot.commands.Auto.AutoShootSequence;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Spindexer.Spindexer;

/**
 * Simple autonomous: shoot the preloaded FUEL, then taxi forward out of the tarmac.
 */
public class ShootPreloadAndTaxi extends SequentialCommandGroup {
    private static final double TAXI_SPEED_MPS = 1.5;
    private static final double TAXI_DURATION_SECONDS = 2.0;

    public ShootPreloadAndTaxi(
            Swerve swerve,
            Supervisor supervisor,
            Flywheel flywheel,
            Spindexer spindexer) {
        addCommands(
                // Shoot the preload
                new AutoShootSequence(supervisor, flywheel, spindexer, 1.5),
                // Brief pause before taxiing
                new WaitCommand(0.25),
                // Drive forward for TAXI_DURATION_SECONDS
                new InstantCommand(
                        () -> swerve.drive(
                                new Translation2d(TAXI_SPEED_MPS, 0),
                                0,
                                true,
                                false),
                        swerve),
                new WaitCommand(TAXI_DURATION_SECONDS),
                // Stop driving
                new InstantCommand(
                        () -> swerve.drive(new Translation2d(0, 0), 0, true, false),
                        swerve));
    }
}
