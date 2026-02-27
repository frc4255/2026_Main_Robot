package frc.robot.subsystems.Shooter.Flywheel;

import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class FlywheelIOInputsAutoLogged extends FlywheelIO.FlywheelIOInputs implements LoggableInputs {
    @Override
    public void toLog(LogTable table) {
        table.put("velocityRadPerSec", velocityRadPerSec);
        table.put("accelerationRadPerSecSq", accelerationRadPerSecSq);
        table.put("appliedVolts", appliedVolts);
        table.put("currentAmps", currentAmps);
    }

    @Override
    public void fromLog(LogTable table) {
        velocityRadPerSec = table.get("velocityRadPerSec", velocityRadPerSec);
        accelerationRadPerSecSq = table.get("accelerationRadPerSecSq", accelerationRadPerSecSq);
        appliedVolts = table.get("appliedVolts", appliedVolts);
        currentAmps = table.get("currentAmps", currentAmps);
    }
}
