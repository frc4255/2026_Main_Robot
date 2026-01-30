package frc.robot.subsystems.Shooter.Flywheel;

import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class FlywheelIOInputsAutoLogged extends FlywheelIO.FlywheelIOInputs implements LoggableInputs {
    @Override
    public void toLog(LogTable table) {
        table.put("velocityMetersPerSecond", velocityMetersPerSecond);
        table.put("accelerationMetersPerSecondSq", accelerationMetersPerSecondSq);
        table.put("appliedVolts", appliedVolts);
        table.put("currentAmps", currentAmps);
    }

    @Override
    public void fromLog(LogTable table) {
        velocityMetersPerSecond = table.get("velocityMetersPerSecond", velocityMetersPerSecond);
        accelerationMetersPerSecondSq =
            table.get("accelerationMetersPerSecondSq", accelerationMetersPerSecondSq);
        appliedVolts = table.get("appliedVolts", appliedVolts);
        currentAmps = table.get("currentAmps", currentAmps);
    }
}
