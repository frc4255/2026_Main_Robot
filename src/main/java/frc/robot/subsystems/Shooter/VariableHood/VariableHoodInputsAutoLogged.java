package frc.robot.subsystems.Shooter.VariableHood;

import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class VariableHoodInputsAutoLogged extends VariableHoodIO.VariableHoodInputs implements LoggableInputs {
    @Override
    public void toLog(LogTable table) {
        table.put("positionRotations", positionRotations);
        table.put("velocityRotationsPerSec", velocityRotationsPerSec);
        table.put("accelerationRotationsPerSecSq", accelerationRotationsPerSecSq);
        table.put("appliedVolts", appliedVolts);
        table.put("currentAmps", currentAmps);
    }

    @Override
    public void fromLog(LogTable table) {
        positionRotations = table.get("positionRotations", positionRotations);
        velocityRotationsPerSec = table.get("velocityRotationsPerSec", velocityRotationsPerSec);
        accelerationRotationsPerSecSq =
                table.get("accelerationRotationsPerSecSq", accelerationRotationsPerSecSq);
        appliedVolts = table.get("appliedVolts", appliedVolts);
        currentAmps = table.get("currentAmps", currentAmps);
    }
}
