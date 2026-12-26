package frc.robot.commands.Safety;

import java.util.function.BooleanSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;

/**
 * Monitors motor faults and sets the motorFault flag in RobotState.
 * UpdateLEDState reads the flag with the highest priority and shows ERROR.
 * The flag is cleared each loop when no fault is present, so the ERROR state
 * automatically clears when the fault resolves.
 */
public class CheckMotorFaults extends Command {
    private final RobotState robotState;
    private final BooleanSupplier faultSupplier;

    public CheckMotorFaults(RobotState robotState, BooleanSupplier faultSupplier) {
        this.robotState = robotState;
        this.faultSupplier = faultSupplier;
        // No subsystem requirements — this command only writes a flag to RobotState.
    }

    @Override
    public void execute() {
        robotState.setMotorFault(faultSupplier.getAsBoolean());
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}

