package frc.robot.subsystems.Spindexer;

import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class SpindexerIOInputsAutoLogged extends SpindexerIO.SpindexerInputs implements LoggableInputs {
    @Override
    public void toLog(LogTable table) {
        table.put("spindexerPositionRot", spindexerPositionRot);
        table.put("spindexerVelocityRotPerSec", spindexerVelocityRotPerSec);
        table.put("spindexerAppliedVolts", spindexerAppliedVolts);
        table.put("spindexerCurrentAmps", spindexerCurrentAmps);
        table.put("rollerVelocityRotPerSec", rollerVelocityRotPerSec);
        table.put("rollerAppliedVolts", rollerAppliedVolts);
        table.put("rollerCurrentAmps", rollerCurrentAmps);
    }

    @Override
    public void fromLog(LogTable table) {
        spindexerPositionRot = table.get("spindexerPositionRot", spindexerPositionRot);
        spindexerVelocityRotPerSec = table.get("spindexerVelocityRotPerSec", spindexerVelocityRotPerSec);
        spindexerAppliedVolts = table.get("spindexerAppliedVolts", spindexerAppliedVolts);
        spindexerCurrentAmps = table.get("spindexerCurrentAmps", spindexerCurrentAmps);
        rollerVelocityRotPerSec = table.get("rollerVelocityRotPerSec", rollerVelocityRotPerSec);
        rollerAppliedVolts = table.get("rollerAppliedVolts", rollerAppliedVolts);
        rollerCurrentAmps = table.get("rollerCurrentAmps", rollerCurrentAmps);
    }
}
