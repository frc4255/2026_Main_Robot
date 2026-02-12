package frc.robot.subsystems.Shooter.Pivot;

import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class PivotIOInputsAutoLogged extends PivotIO.PivotIOInputs implements LoggableInputs {
    @Override
    public void toLog(LogTable table) {
        table.put("positionRad", positionRad);
        table.put("velocityRadPerSec", velocityRadPerSec);
        table.put("accelerationRadPerSecSq", accelerationRadPerSecSq);
        table.put("appliedVolts", appliedVolts);
        table.put("currentAmps", currentAmps);
        table.put("encoder0AbsoluteRot", encoder0AbsoluteRot);
        table.put("encoder1AbsoluteRot", encoder1AbsoluteRot);
    }

    @Override
    public void fromLog(LogTable table) {
        positionRad = table.get("positionRad", positionRad);
        velocityRadPerSec = table.get("velocityRadPerSec", velocityRadPerSec);
        accelerationRadPerSecSq = table.get("accelerationRadPerSecSq", accelerationRadPerSecSq);
        appliedVolts = table.get("appliedVolts", appliedVolts);
        currentAmps = table.get("currentAmps", currentAmps);
        encoder0AbsoluteRot = table.get("encoder0AbsoluteRot", encoder0AbsoluteRot);
        encoder1AbsoluteRot = table.get("encoder1AbsoluteRot", encoder1AbsoluteRot);
    }
}
