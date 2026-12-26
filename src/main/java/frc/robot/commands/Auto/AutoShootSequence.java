package frc.robot.commands.Auto;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc.robot.RobotState;
import frc.robot.Swerve.Swerve;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Shooter.VariableHood.VariableHood;
import frc.robot.subsystems.Spindexer.Spindexer;

public class AutoShootSequence extends SequentialCommandGroup {

    public AutoShootSequence(Flywheel flywheel, VariableHood hood,
                              Spindexer spindexer, RobotState robotState,
                              Swerve drive, double feedSeconds) {
        addCommands(
            // Stop the drive
            new InstantCommand(() -> drive.drive(
                new Translation2d(0, 0), 0, true, false), drive),

            // Wait for robotState to have valid shot params
            new WaitCommand(0.2),

            // Spin up flywheel and set hood — exactly what handleShooting() does
            new InstantCommand(() -> {
                flywheel.shoot();
                flywheel.speedRequest(robotState.getShooterRPM());
                hood.setAngleDegrees(robotState.getHoodAngleDeg());
            }, flywheel, hood),

            // Wait for flywheel to be ready
            new WaitUntilCommand(flywheel::isReady).withTimeout(2.0),

            // Feed — exactly what handleShooting() does when ready
            new InstantCommand(spindexer::runSpindexer, spindexer),
            new WaitCommand(feedSeconds),
            new InstantCommand(spindexer::stopSpindexer, spindexer),

            // Clean up
            new InstantCommand(() -> {
                flywheel.coastDown();
                hood.goToStowed();
            }, flywheel, hood)
        );
    }
}