package frc.robot.subsystems.Intake;

import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class IntakeIOInputsAutoLogged extends IntakeIO.IntakeInputs implements LoggableInputs {
    @Override
    public void toLog(LogTable table) {
        table.put("pivotPositionRot", pivotPositionRot);
        table.put("pivotVelocityRotPerSec", pivotVelocityRotPerSec);
        table.put("pivotAppliedVolts", pivotAppliedVolts);
        table.put("pivotCurrentAmps", pivotCurrentAmps);
        table.put("rollerVelocityRotPerSec", rollerVelocityRotPerSec);
        table.put("rollerAppliedVolts", rollerAppliedVolts);
        table.put("rollerCurrentAmps", rollerCurrentAmps);
    }

    @Override
    public void fromLog(LogTable table) {
        pivotPositionRot = table.get("pivotPositionRot", pivotPositionRot);
        pivotVelocityRotPerSec = table.get("pivotVelocityRotPerSec", pivotVelocityRotPerSec);
        pivotAppliedVolts = table.get("pivotAppliedVolts", pivotAppliedVolts);
        pivotCurrentAmps = table.get("pivotCurrentAmps", pivotCurrentAmps);
        rollerVelocityRotPerSec = table.get("rollerVelocityRotPerSec", rollerVelocityRotPerSec);
        rollerAppliedVolts = table.get("rollerAppliedVolts", rollerAppliedVolts);
        rollerCurrentAmps = table.get("rollerCurrentAmps", rollerCurrentAmps);
    }
}
