package frc.robot.commands.Auto;

import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.RobotState;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Shooter.Turret.Turret;
import frc.robot.subsystems.Shooter.VariableHood.VariableHood;
import frc.robot.subsystems.Spindexer.Spindexer;

public class AutoShootSequence extends SequentialCommandGroup {

    public AutoShootSequence(Flywheel flywheel, Spindexer spindexer,
                              VariableHood hood, Turret turret,
                              RobotState robotState, double feedSeconds) {
        addCommands(
            // Spin up flywheel and set hood to shot model angle
            new InstantCommand(() -> {
                flywheel.shoot();
                flywheel.speedRequest(robotState.getShooterRPM());
                hood.setAngleDegrees(robotState.getHoodAngleDeg());
            }, flywheel, hood),

            // Wait until flywheel is at speed (max 2s timeout so auto doesn't stall)
            new WaitUntilCommand(flywheel::isReady).withTimeout(2.0),

            // Feed for the specified duration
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