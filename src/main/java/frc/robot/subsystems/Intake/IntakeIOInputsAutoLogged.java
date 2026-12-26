package frc.robot.subsystems.Intake;

import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class IntakeIOInputsAutoLogged extends IntakeIO.IntakeInputs implements LoggableInputs {
    @Override
    public void toLog(LogTable table) {
        table.put("extensionPositionMeters", extensionPositionMeters);
        table.put("extensionVelocityMetersPerSec", extensionVelocityMetersPerSec);
        table.put("extensionAppliedVolts", extensionAppliedVolts);
        table.put("extensionCurrentAmps", extensionCurrentAmps);
        table.put("rollerVelocityRotPerSec", rollerVelocityRotPerSec);
        table.put("rollerAppliedVolts", rollerAppliedVolts);
        table.put("rollerCurrentAmps", rollerCurrentAmps);
    }

    @Override
    public void fromLog(LogTable table) {
        extensionPositionMeters = table.get("extensionPositionMeters", extensionPositionMeters);
        extensionVelocityMetersPerSec = table.get("extensionVelocityMetersPerSec", extensionVelocityMetersPerSec);
        extensionAppliedVolts = table.get("extensionAppliedVolts", extensionAppliedVolts);
        extensionCurrentAmps = table.get("extensionCurrentAmps", extensionCurrentAmps);
        rollerVelocityRotPerSec = table.get("rollerVelocityRotPerSec", rollerVelocityRotPerSec);
        rollerAppliedVolts = table.get("rollerAppliedVolts", rollerAppliedVolts);
        rollerCurrentAmps = table.get("rollerCurrentAmps", rollerCurrentAmps);
    }
}
