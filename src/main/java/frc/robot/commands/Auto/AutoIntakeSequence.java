package frc.robot.commands.Auto;

import java.util.function.BooleanSupplier;

import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc.robot.Supervisor;
import frc.robot.commands.Supervisor.SetSupervisorMode;

/**
 * Autonomous intake helper: enter INTAKING mode, run until a condition is met (time or distance),
 * then return to IDLE.
 */
public class AutoIntakeSequence extends SequentialCommandGroup {
    public AutoIntakeSequence(Supervisor supervisor, double timeoutSeconds) {
        this(supervisor, () -> false, timeoutSeconds);
    }

    public AutoIntakeSequence(
            Supervisor supervisor, BooleanSupplier exitCondition, double timeoutSeconds) {
        super(
                new SetSupervisorMode(supervisor, Supervisor.Mode.INTAKING),
                new WaitUntilCommand(exitCondition).withTimeout(timeoutSeconds),
                new SetSupervisorMode(supervisor, Supervisor.Mode.IDLE));
    }
}
