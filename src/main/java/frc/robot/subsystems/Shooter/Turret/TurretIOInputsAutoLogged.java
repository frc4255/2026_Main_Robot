package frc.robot.subsystems.Shooter.Turret;

import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class TurretIOInputsAutoLogged extends TurretIO.TurretIOInputs implements LoggableInputs {
    @Override
    public void toLog(LogTable table) {
        table.put("positionRad", positionRad);
        table.put("velocityRadPerSec", velocityRadPerSec);
        table.put("accelerationRadPerSecSq", accelerationRadPerSecSq);
        table.put("appliedVolts", appliedVolts);
        table.put("currentAmps", currentAmps);
        table.put("motorPositionRotations", motorPositionRotations);
    }

    @Override
    public void fromLog(LogTable table) {
        positionRad = table.get("positionRad", positionRad);
        velocityRadPerSec = table.get("velocityRadPerSec", velocityRadPerSec);
        accelerationRadPerSecSq = table.get("accelerationRadPerSecSq", accelerationRadPerSecSq);
        appliedVolts = table.get("appliedVolts", appliedVolts);
        currentAmps = table.get("currentAmps", currentAmps);
        motorPositionRotations = table.get("motorPositionRotations", motorPositionRotations);
    }
}
