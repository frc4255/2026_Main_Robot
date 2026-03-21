package frc.robot.commands.Targeting;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.RobotState;
import frc.robot.subsystems.Shooter.Turret.Turret;
import org.littletonrobotics.junction.Logger;

/**
 * Computes turret lead angle with chassis velocity compensation using RobotState helper and logs
 * the result. Uses a two-pass unwrap internally.
 */
public class ComputeVelocityCompensatedLeadAngle extends InstantCommand {
    public ComputeVelocityCompensatedLeadAngle(
            RobotState robotState,
            Turret turret,
            Supplier<Rotation2d> headingSupplier,
            DoubleSupplier omegaRadPerSecSupplier,
            double dtSeconds) {
        super(() -> {
            RobotState.TurretControlOutput output = robotState.calculateTurretControl(
                    headingSupplier.get(),
                    omegaRadPerSecSupplier.getAsDouble(),
                    turret.getAngleRadians(),
                    turret.getVelocityRadPerSec(),
                    dtSeconds);

            Logger.recordOutput("Targeting/LeadGoalRobotRad", output.goalRobotRad());
            Logger.recordOutput("Targeting/LeadVelocityFFRadPerSec", output.velocityFeedforwardRadPerSec());
            Logger.recordOutput("Targeting/LeadFieldSetpointRad", output.fieldSetpointRad());
            Logger.recordOutput("Targeting/LeadRobotRelativeSetpointRad", output.robotRelativeSetpointRad());
            Logger.recordOutput("Targeting/LeadUnwrappedGoalRad", output.unwrappedGoalRad());
            Logger.recordOutput("Targeting/LeadDesiredVelRadPerSec", output.desiredVelocityRadPerSec());
        });
    }
}
